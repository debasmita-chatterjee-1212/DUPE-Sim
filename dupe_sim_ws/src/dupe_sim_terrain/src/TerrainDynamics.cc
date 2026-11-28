// DUPE-Sim terrain dynamics: time-varying traction under each wheel.
//
// A gz-sim world system. Every physics step it looks up, for each listed wheel link:
//   - the terrain class at the wheel's (x, y)  (base class + geometric regions, later wins)
//   - the wetness w in [0, 1] at (x, y, t)    (wetness events ramp from 0 to 1)
// and sets the wheel's slip compliance to lerp(dry, wet, w) of that class, by attaching a
// components::WheelSlipCmd to the wheel link. Gazebo's WheelSlip system (on the robot)
// consumes the command, so the change happens inside the physics loop: deterministic.
//
// Ground truth (class, wetness, compliance per wheel) is written to a CSV for the evaluator.
// Nothing here is visible to the robot.
//
// SDF (inside <world>):
// <plugin filename="dupe_sim_terrain_dynamics" name="dupe_sim::TerrainDynamics">
//   <base_class>gravel</base_class>
//   <class><name>gravel</name><dry_lon>0</dry_lon><dry_lat>0</dry_lat>
//          <wet_lon>0.3</wet_lon><wet_lat>0.3</wet_lat></class>
//   <region><class>mud</class><shape>circle</shape><cx>5</cx><cy>0</cy><r>4</r></region>
//   <region><class>grass</class><shape>rect</shape>
//           <x_min>-10</x_min><y_min>-5</y_min><x_max>0</x_max><y_max>5</y_max></region>
//   <wetness_event><t_start>30</t_start><ramp>10</ramp><shape>all</shape></wetness_event>
//   <wheel>ugv_01::left_wheel</wheel>
//   <wheel>ugv_01::right_wheel</wheel>
//   <log_file>/home/user/dupe_sim_logs/terrain_x.csv</log_file>
//   <log_period>0.02</log_period>
// </plugin>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/wheel_slip_parameters_cmd.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/WheelSlipCmd.hh>
#include <sdf/Element.hh>

namespace dupe_sim
{

struct Shape
{
  enum class Kind { kAll, kCircle, kRect };
  Kind kind{Kind::kAll};
  double cx{0}, cy{0}, r{0};
  double x_min{0}, y_min{0}, x_max{0}, y_max{0};

  bool Contains(double x, double y) const
  {
    switch (kind) {
      case Kind::kCircle: return std::hypot(x - cx, y - cy) <= r;
      case Kind::kRect: return x >= x_min && x <= x_max && y >= y_min && y <= y_max;
      default: return true;
    }
  }
};

struct TerrainClass
{
  std::string name;
  double dry_lon{0}, dry_lat{0}, wet_lon{0}, wet_lat{0};
};

struct Region
{
  int cls{0};
  Shape shape;
};

struct WetnessEvent
{
  double t_start{0};
  double ramp{1};
  Shape shape;
};

struct Wheel
{
  std::string model;
  std::string link;
  gz::sim::Entity entity{gz::sim::kNullEntity};
  double last_lon{-1.0};
  double last_lat{-1.0};
};

class TerrainDynamics
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & /*entity*/,
    const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & /*ecm*/,
    gz::sim::EventManager & /*eventMgr*/) override
  {
    auto elem = sdf->Clone();

    for (auto c = elem->FindElement("class"); c; c = c->GetNextElement("class")) {
      TerrainClass tc;
      tc.name = c->Get<std::string>("name", "").first;
      tc.dry_lon = c->Get<double>("dry_lon", 0.0).first;
      tc.dry_lat = c->Get<double>("dry_lat", 0.0).first;
      tc.wet_lon = c->Get<double>("wet_lon", tc.dry_lon).first;
      tc.wet_lat = c->Get<double>("wet_lat", tc.dry_lat).first;
      classes_.push_back(tc);
    }
    if (classes_.empty()) {
      gzerr << "[TerrainDynamics] no <class> defined; plugin disabled\n";
      return;
    }
    const auto base = elem->Get<std::string>("base_class", classes_.front().name).first;
    base_class_ = ClassIndex(base);
    if (base_class_ < 0) {
      gzerr << "[TerrainDynamics] unknown base_class '" << base << "'; using first class\n";
      base_class_ = 0;
    }

    for (auto r = elem->FindElement("region"); r; r = r->GetNextElement("region")) {
      const auto name = r->Get<std::string>("class", "").first;
      const int idx = ClassIndex(name);
      if (idx < 0) {
        gzerr << "[TerrainDynamics] region uses unknown class '" << name << "'; skipped\n";
        continue;
      }
      regions_.push_back({idx, ParseShape(r)});
    }

    for (auto e = elem->FindElement("wetness_event"); e;
      e = e->GetNextElement("wetness_event"))
    {
      WetnessEvent ev;
      ev.t_start = e->Get<double>("t_start", 0.0).first;
      ev.ramp = std::max(1e-3, e->Get<double>("ramp", 1.0).first);
      ev.shape = ParseShape(e);
      events_.push_back(ev);
    }

    for (auto w = elem->FindElement("wheel"); w; w = w->GetNextElement("wheel")) {
      const auto scoped = w->Get<std::string>();
      const auto sep = scoped.find("::");
      if (sep == std::string::npos) {
        gzerr << "[TerrainDynamics] wheel '" << scoped << "' must be <model>::<link>\n";
        continue;
      }
      Wheel wheel;
      wheel.model = scoped.substr(0, sep);
      wheel.link = scoped.substr(sep + 2);
      wheels_.push_back(wheel);
    }

    log_period_ = elem->Get<double>("log_period", 0.02).first;
    const auto log_file = elem->Get<std::string>("log_file", "").first;
    if (!log_file.empty()) {
      log_.open(log_file);
      if (log_) {
        log_ << "t,wheel,x,y,class,wetness,slip_lon,slip_lat\n";
        log_ << std::fixed << std::setprecision(5);
      } else {
        gzerr << "[TerrainDynamics] cannot open log file " << log_file << "\n";
      }
    }

    enabled_ = true;
    gzmsg << "[TerrainDynamics] " << classes_.size() << " classes, " << regions_.size()
          << " regions, " << events_.size() << " wetness events, " << wheels_.size()
          << " wheels" << (log_.is_open() ? ", logging to " + log_file : "") << "\n";
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & info,
    gz::sim::EntityComponentManager & ecm) override
  {
    if (!enabled_) {
      return;
    }
    const double t = std::chrono::duration<double>(info.simTime).count();
    const bool log_now = log_.is_open() && !info.paused && t - last_log_t_ >= log_period_ - 1e-9;

    for (auto & w : wheels_) {
      if (w.entity == gz::sim::kNullEntity && !Resolve(w, ecm)) {
        continue;  // robot not spawned yet
      }
      const auto pose = gz::sim::worldPose(w.entity, ecm);
      const double x = pose.Pos().X();
      const double y = pose.Pos().Y();

      const int cls = ClassAt(x, y);
      const double wet = WetnessAt(x, y, t);
      const auto & c = classes_[cls];
      const double lon = c.dry_lon + wet * (c.wet_lon - c.dry_lon);
      const double lat = c.dry_lat + wet * (c.wet_lat - c.dry_lat);

      if (std::abs(lon - w.last_lon) > 1e-6 || std::abs(lat - w.last_lat) > 1e-6) {
        gz::msgs::WheelSlipParametersCmd msg;
        msg.set_slip_compliance_longitudinal(lon);
        msg.set_slip_compliance_lateral(lat);
        auto * comp = ecm.Component<gz::sim::components::WheelSlipCmd>(w.entity);
        if (comp) {
          comp->Data() = msg;
        } else {
          ecm.CreateComponent(w.entity, gz::sim::components::WheelSlipCmd(msg));
        }
        w.last_lon = lon;
        w.last_lat = lat;
      }

      if (log_now) {
        log_ << t << ',' << w.model << "::" << w.link << ',' << x << ',' << y << ','
             << c.name << ',' << wet << ',' << lon << ',' << lat << '\n';
      }
    }
    if (log_now) {
      last_log_t_ = t;
      if (++log_count_ % 25 == 0) {
        log_.flush();  // Gazebo may crash on exit; keep at most ~0.5 s unwritten
      }
    }
  }

private:
  int ClassIndex(const std::string & name) const
  {
    for (size_t i = 0; i < classes_.size(); ++i) {
      if (classes_[i].name == name) {
        return static_cast<int>(i);
      }
    }
    return -1;
  }

  static Shape ParseShape(const sdf::ElementPtr & e)
  {
    Shape s;
    const auto kind = e->Get<std::string>("shape", "all").first;
    if (kind == "circle") {
      s.kind = Shape::Kind::kCircle;
      s.cx = e->Get<double>("cx", 0.0).first;
      s.cy = e->Get<double>("cy", 0.0).first;
      s.r = e->Get<double>("r", 0.0).first;
    } else if (kind == "rect") {
      s.kind = Shape::Kind::kRect;
      s.x_min = e->Get<double>("x_min", 0.0).first;
      s.y_min = e->Get<double>("y_min", 0.0).first;
      s.x_max = e->Get<double>("x_max", 0.0).first;
      s.y_max = e->Get<double>("y_max", 0.0).first;
    }
    return s;
  }

  int ClassAt(double x, double y) const
  {
    int cls = base_class_;
    for (const auto & r : regions_) {
      if (r.shape.Contains(x, y)) {
        cls = r.cls;  // later regions override earlier ones
      }
    }
    return cls;
  }

  double WetnessAt(double x, double y, double t) const
  {
    double w = 0.0;
    for (const auto & ev : events_) {
      if (t > ev.t_start && ev.shape.Contains(x, y)) {
        w = std::max(w, std::min(1.0, (t - ev.t_start) / ev.ramp));
      }
    }
    return w;
  }

  static bool Resolve(Wheel & w, gz::sim::EntityComponentManager & ecm)
  {
    const auto model_entity = ecm.EntityByComponents(
      gz::sim::components::Model(), gz::sim::components::Name(w.model));
    if (model_entity == gz::sim::kNullEntity) {
      return false;
    }
    const auto link = gz::sim::Model(model_entity).LinkByName(ecm, w.link);
    if (link == gz::sim::kNullEntity) {
      return false;
    }
    w.entity = link;
    gzmsg << "[TerrainDynamics] controlling " << w.model << "::" << w.link << "\n";
    return true;
  }

  bool enabled_{false};
  std::vector<TerrainClass> classes_;
  int base_class_{0};
  std::vector<Region> regions_;
  std::vector<WetnessEvent> events_;
  std::vector<Wheel> wheels_;
  std::ofstream log_;
  double log_period_{0.02};
  double last_log_t_{-1e9};
  size_t log_count_{0};
};

}  // namespace dupe_sim

GZ_ADD_PLUGIN(
  dupe_sim::TerrainDynamics,
  gz::sim::System,
  dupe_sim::TerrainDynamics::ISystemConfigure,
  dupe_sim::TerrainDynamics::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(dupe_sim::TerrainDynamics, "dupe_sim::TerrainDynamics")
