// DUPE-Sim terrain dynamics: everything the terrain does to the robot and to other agents.
//
// A gz-sim world system, run every physics step (deterministic, no messaging):
//
// 1. Wheel slip. For each listed wheel: terrain class at (x, y) (base class + geometric
//    regions, later wins) and wetness w in [0, 1] at (x, y, t) (wetness events ramp 0 -> 1).
//    Slip compliance = lerp(dry, wet, w) of that class, sent to Gazebo's WheelSlip system by
//    attaching components::WheelSlipCmd to the wheel link.
// 2. Rolling resistance. A drag force on the robot's base link opposing its horizontal
//    velocity, |F| = rr * m * g, rr = lerp(rr_dry, rr_wet, w) of the class under the robot.
// 3. Agents. Kinematic pedestrians and vehicles (models in the world) moved along waypoint,
//    constant-velocity or seeded random-walk paths. Optionally they follow the ground height
//    (heightmap lookup) and their speed depends on the terrain class, wetness and uphill grade.
//    Optional <reaction> (week 14): agents react to the robot (ground-truth pose of robot_link).
//    Pedestrians that see the robot (within range, inside fov_deg around their heading) predict
//    the closest approach at constant velocities (up to horizon s); if it is under clearance
//    (centre to centre) they sidestep away from it (velocity += gain * (clearance - d_ca) /
//    max(t_ca, 0.5) along the separating direction, speed capped at 1.2x) and, once within
//    clearance + 0.3 m, they stop walking towards it. Vehicles only brake for a robot in their
//    lane (ahead, lateral offset < veh_lat): speed x clamp((distance ahead - 1) / 2, 0, 1).
//    The intended heading (waypoint / random walk) is kept, so they resume their path after.
//
// 4. Visual overlay (GUI only). The terrain classes are painted on the ground as translucent
//    coloured patches (gravel grey, grass green, mud brown, or <color> per class) that darken
//    as they get wet. Drawn as Gazebo markers with GUI visibility: sensors and physics never
//    see them, and with no GUI (headless) nothing is sent.
//
// Ground truth goes to CSV files for the evaluator; nothing here is visible to the robot.
//
// SDF (inside <world>), all sections optional except at least one <class>:
// <plugin filename="dupe_sim_terrain_dynamics" name="dupe_sim::TerrainDynamics">
//   <base_class>gravel</base_class>
//   <class><name>gravel</name><dry_lon>0.08</dry_lon><dry_lat>0.08</dry_lat>
//          <wet_lon>0.32</wet_lon><wet_lat>0.32</wet_lat>
//          <rr_dry>0.03</rr_dry><rr_wet>0.04</rr_wet>
//          <ped_dry>1.0</ped_dry><ped_wet>0.9</ped_wet><veh_dry>1.0</veh_dry><veh_wet>0.85</veh_wet>
//   </class>
//   <region><class>mud</class><shape>circle</shape><cx>5</cx><cy>0</cy><r>4</r></region>
//   <wetness_event><t_start>30</t_start><ramp>10</ramp><shape>all</shape></wetness_event>
//   <wheel>ugv_01::left_wheel</wheel>
//   <robot_link>ugv_01::base_footprint</robot_link><robot_mass>12.5</robot_mass>
//   <heightmap><file>/path/terrain.height</file><spacing>n</spacing>
//              <flip_x>false</flip_x><flip_y>true</flip_y><transpose>false</transpose></heightmap>
//   <agent><name>ped_1</name><type>pedestrian</type><motion>waypoints</motion><speed>1.2</speed>
//          <waypoints>6 -4; 6 6</waypoints></agent>
//   <agent><name>veh_1</name><type>vehicle</type><motion>constant_velocity</motion>
//          <speed>1.0</speed><x>-12</x><y>-8</y><heading_deg>30</heading_deg></agent>
//   <agent><name>ped_2</name><type>pedestrian</type><motion>random_walk</motion>
//          <speed>1.0</speed><x>-6</x><y>6</y><seed>3</seed><turn_sigma_deg>40</turn_sigma_deg></agent>
//   <bounds>28</bounds>
//   <reaction><enabled>true</enabled><range>4</range><clearance>1.2</clearance>
//             <horizon>3</horizon><gain>1</gain><fov_deg>200</fov_deg><veh_lat>1</veh_lat></reaction>
//   <agents_follow_terrain>true</agents_follow_terrain>
//   <agent_speed_from_terrain>true</agent_speed_from_terrain>
//   <rolling_resistance>true</rolling_resistance>
//   <log_file>/path/terrain_x.csv</log_file><agent_log_file>/path/agents_x.csv</agent_log_file>
//   <log_period>0.02</log_period>
//   <overlay><enabled>true</enabled><cell>0.5</cell><lift>0.03</lift><alpha>0.45</alpha>
//            <half_extent>32</half_extent><grid>4</grid></overlay>
// (grid = spacing in m of grid lines draped over the ground; 0 = none)
// </plugin>
// Optional per class: <color>0.3 0.55 0.2</color> (overlay colour, RGB 0-1).

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <memory>
#include <map>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/marker.pb.h>
#include <gz/msgs/wheel_slip_parameters_cmd.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/WheelSlipCmd.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace dupe_sim
{

constexpr double kGravity = 9.81;

// ------------------------------------------------------------------------------------------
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
  double rr_dry{0}, rr_wet{0};              // rolling-resistance coefficient
  double ped_dry{1}, ped_wet{1};            // pedestrian speed factor
  double veh_dry{1}, veh_wet{1};            // vehicle speed factor
  double rgb[3]{0.6, 0.6, 0.6};             // overlay colour
};

// Default overlay colours by class name; anything else cycles through a fixed palette.
inline void DefaultColour(const std::string & name, size_t index, double rgb[3])
{
  static const std::map<std::string, std::array<double, 3>> named = {
    {"gravel", {0.62, 0.60, 0.56}}, {"grass", {0.30, 0.58, 0.20}},
    {"mud", {0.45, 0.30, 0.15}}, {"sand", {0.85, 0.75, 0.50}},
    {"snow", {0.92, 0.94, 0.97}}, {"ice", {0.70, 0.85, 0.95}},
    {"rock", {0.45, 0.45, 0.48}}, {"ground", {0.55, 0.52, 0.45}}};
  static const std::array<std::array<double, 3>, 4> cycle = {{
    {0.80, 0.40, 0.70}, {0.20, 0.60, 0.80}, {0.85, 0.65, 0.20}, {0.50, 0.75, 0.50}}};
  const auto it = named.find(name);
  const auto & c = it != named.end() ? it->second : cycle[index % cycle.size()];
  for (int i = 0; i < 3; ++i) {
    rgb[i] = c[i];
  }
}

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

// ------------------------------------------------------------------------------------------
// Height grid exported by make_terrain_world.py. The image-to-world mapping is configurable
// because it must match Gazebo's (found by check_height_mapping.py). Mirrors height_at() there.
struct Heightmap
{
  bool valid{false};
  int n{0};
  double spacing{0};
  bool flip_x{false}, flip_y{true}, transpose{false};
  std::vector<float> h;

  bool Load(const std::string & path, const std::string & spacing_mode)
  {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
      return false;
    }
    int32_t n32 = 0;
    double size_xy = 0;
    f.read(reinterpret_cast<char *>(&n32), sizeof(n32));
    f.read(reinterpret_cast<char *>(&size_xy), sizeof(size_xy));
    if (!f || n32 < 2) {
      return false;
    }
    n = n32;
    h.resize(static_cast<size_t>(n) * n);
    f.read(reinterpret_cast<char *>(h.data()), static_cast<std::streamsize>(h.size() * 4));
    if (!f) {
      return false;
    }
    spacing = size_xy / (spacing_mode == "n-1" ? n - 1 : n);
    valid = true;
    return true;
  }

  double Height(double x, double y) const
  {
    if (!valid) {
      return 0.0;
    }
    const double half = spacing * (n - 1) / 2.0;
    double u = (x + half) / spacing;
    double v = (y + half) / spacing;
    if (flip_x) {u = (n - 1) - u;}
    if (flip_y) {v = (n - 1) - v;}
    double col = transpose ? v : u;
    double row = transpose ? u : v;
    const double hi = n - 1 - 1e-9;
    col = std::clamp(col, 0.0, hi);
    row = std::clamp(row, 0.0, hi);
    const int c0 = static_cast<int>(col);
    const int r0 = static_cast<int>(row);
    const double fc = col - c0;
    const double fr = row - r0;
    auto at = [this](int r, int c) {return static_cast<double>(h[static_cast<size_t>(r) * n + c]);};
    return (1 - fr) * ((1 - fc) * at(r0, c0) + fc * at(r0, c0 + 1)) +
           fr * ((1 - fc) * at(r0 + 1, c0) + fc * at(r0 + 1, c0 + 1));
  }

  // Rise per metre in direction (dx, dy) (unit vector), central difference over 0.5 m.
  double Grade(double x, double y, double dx, double dy) const
  {
    const double d = 0.25;
    return (Height(x + d * dx, y + d * dy) - Height(x - d * dx, y - d * dy)) / (2 * d);
  }
};

// ------------------------------------------------------------------------------------------
struct Agent
{
  std::string name;
  bool vehicle{false};
  enum class Motion { kWaypoints, kConstantVelocity, kRandomWalk } motion{Motion::kWaypoints};
  double speed{1.0};
  std::vector<std::pair<double, double>> waypoints;
  size_t wp{0};
  double x{0}, y{0}, z{0}, heading{0};
  double turn_sigma{0.7};
  double next_turn_t{1.0};
  std::mt19937 rng;
  std::normal_distribution<double> normal{0.0, 1.0};
  gz::sim::Entity entity{gz::sim::kNullEntity};
  double cur_speed{0};
  double yaw{0};          // pose heading = direction of actual motion (differs while reacting)
  double int_speed{0};    // speed it would have had without reacting to the robot
  bool placed{false};
};

// ------------------------------------------------------------------------------------------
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
      tc.rr_dry = c->Get<double>("rr_dry", 0.0).first;
      tc.rr_wet = c->Get<double>("rr_wet", tc.rr_dry).first;
      tc.ped_dry = c->Get<double>("ped_dry", 1.0).first;
      tc.ped_wet = c->Get<double>("ped_wet", tc.ped_dry).first;
      tc.veh_dry = c->Get<double>("veh_dry", 1.0).first;
      tc.veh_wet = c->Get<double>("veh_wet", tc.veh_dry).first;
      DefaultColour(tc.name, classes_.size(), tc.rgb);
      if (c->HasElement("color")) {
        std::stringstream col(c->Get<std::string>("color"));
        double r, g, b;
        if (col >> r >> g >> b) {
          tc.rgb[0] = r; tc.rgb[1] = g; tc.rgb[2] = b;
        }
      }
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
      Wheel wheel;
      if (SplitScoped(w->Get<std::string>(), wheel.model, wheel.link)) {
        wheels_.push_back(wheel);
      }
    }

    const auto robot_link = elem->Get<std::string>("robot_link", "").first;
    if (!robot_link.empty()) {
      SplitScoped(robot_link, robot_model_, robot_link_name_);
    }
    robot_mass_ = elem->Get<double>("robot_mass", 12.5).first;
    rolling_resistance_ = elem->Get<bool>("rolling_resistance", true).first;

    if (elem->HasElement("heightmap")) {
      auto hm = elem->GetElement("heightmap");
      heightmap_.flip_x = hm->Get<bool>("flip_x", false).first;
      heightmap_.flip_y = hm->Get<bool>("flip_y", true).first;
      heightmap_.transpose = hm->Get<bool>("transpose", false).first;
      const auto file = hm->Get<std::string>("file", "").first;
      const auto spacing = hm->Get<std::string>("spacing", "n").first;
      if (!heightmap_.Load(file, spacing)) {
        gzerr << "[TerrainDynamics] cannot read heightmap '" << file
              << "'; agents will move on z = 0\n";
      }
    }

    follow_terrain_ = elem->Get<bool>("agents_follow_terrain", true).first;
    speed_from_terrain_ = elem->Get<bool>("agent_speed_from_terrain", true).first;
    bounds_ = elem->Get<double>("bounds", 28.0).first;
    for (auto a = elem->FindElement("agent"); a; a = a->GetNextElement("agent")) {
      agents_.push_back(ParseAgent(a));
    }
    if (elem->HasElement("reaction")) {
      auto r = elem->GetElement("reaction");
      react_.enabled = r->Get<bool>("enabled", true).first;
      react_.range = r->Get<double>("range", 4.0).first;
      react_.clearance = r->Get<double>("clearance", 1.2).first;
      react_.horizon = r->Get<double>("horizon", 3.0).first;
      react_.gain = r->Get<double>("gain", 1.0).first;
      react_.cos_half_fov = std::cos(r->Get<double>("fov_deg", 200.0).first * M_PI / 360.0);
      react_.veh_lat = r->Get<double>("veh_lat", 1.0).first;
      if (react_.enabled && robot_model_.empty()) {
        gzerr << "[TerrainDynamics] <reaction> needs <robot_link>; agents will not react\n";
        react_.enabled = false;
      }
    }

    log_period_ = elem->Get<double>("log_period", 0.02).first;
    OpenLog(elem->Get<std::string>("log_file", "").first, log_,
      "t,wheel,x,y,class,wetness,slip_lon,slip_lat,rr");
    OpenLog(elem->Get<std::string>("agent_log_file", "").first, agent_log_,
      "t,agent,type,x,y,z,heading,speed,class,wetness,intent_heading,intent_speed");

    if (elem->HasElement("overlay")) {
      auto ov = elem->GetElement("overlay");
      overlay_.enabled = ov->Get<bool>("enabled", true).first;
      overlay_.cell = std::max(0.1, ov->Get<double>("cell", 0.5).first);
      overlay_.lift = ov->Get<double>("lift", 0.03).first;
      overlay_.alpha = std::clamp(ov->Get<double>("alpha", 0.45).first, 0.05, 1.0);
      overlay_.half = ov->Get<double>("half_extent", 32.0).first;
      overlay_.grid = std::max(0.0, ov->Get<double>("grid", 4.0).first);
      if (overlay_.enabled) {
        BuildOverlayGrid();
      }
    }

    enabled_ = true;
    gzmsg << "[TerrainDynamics] " << classes_.size() << " classes, " << regions_.size()
          << " regions, " << events_.size() << " wetness events, " << wheels_.size()
          << " wheels, " << agents_.size() << " agents, heightmap "
          << (heightmap_.valid ? "loaded (" + std::to_string(heightmap_.n) + " px)" : "none")
          << ", agent reaction " << (react_.enabled ? "on" : "off")
          << ", rolling resistance " << (rolling_resistance_ && !robot_model_.empty() ? "on" : "off")
          << ", overlay " << (overlay_.enabled ? "on (" + std::to_string(overlay_.nx) + "x" +
                              std::to_string(overlay_.nx) + " cells)" : "off")
          << "\n";
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & info,
    gz::sim::EntityComponentManager & ecm) override
  {
    if (!enabled_) {
      return;
    }
    const double t = std::chrono::duration<double>(info.simTime).count();
    const double dt = std::chrono::duration<double>(info.dt).count();
    const bool log_now = !info.paused && t - last_log_t_ >= log_period_ - 1e-9;

    UpdateWheels(ecm, t, log_now);
    if (!info.paused) {
      ApplyRollingResistance(ecm, t);
    }
    UpdateAgents(ecm, t, info.paused ? 0.0 : dt, log_now);
    if (overlay_.enabled) {
      UpdateOverlay(t);  // reads terrain state only; no effect on the simulation
    }

    if (log_now) {
      last_log_t_ = t;
      if (++log_count_ % 25 == 0) {
        log_.flush();   // Gazebo may crash on exit; keep at most ~0.5 s unwritten
        agent_log_.flush();
      }
    }
  }

private:
  // --- terrain queries ----------------------------------------------------------------------
  int ClassIndex(const std::string & name) const
  {
    for (size_t i = 0; i < classes_.size(); ++i) {
      if (classes_[i].name == name) {
        return static_cast<int>(i);
      }
    }
    return -1;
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

  static double Lerp(double a, double b, double w) {return a + w * (b - a);}

  // --- 1. wheel slip ------------------------------------------------------------------------
  void UpdateWheels(gz::sim::EntityComponentManager & ecm, double t, bool log_now)
  {
    for (auto & w : wheels_) {
      if (w.entity == gz::sim::kNullEntity) {
        w.entity = FindLink(ecm, w.model, w.link);
        if (w.entity == gz::sim::kNullEntity) {
          continue;  // robot not spawned yet
        }
      }
      const auto pose = gz::sim::worldPose(w.entity, ecm);
      const double x = pose.Pos().X();
      const double y = pose.Pos().Y();
      const auto & c = classes_[ClassAt(x, y)];
      const double wet = WetnessAt(x, y, t);
      const double lon = Lerp(c.dry_lon, c.wet_lon, wet);
      const double lat = Lerp(c.dry_lat, c.wet_lat, wet);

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
      if (log_now && log_.is_open()) {
        log_ << t << ',' << w.model << "::" << w.link << ',' << x << ',' << y << ','
             << c.name << ',' << wet << ',' << lon << ',' << lat << ','
             << (rolling_resistance_ ? Lerp(c.rr_dry, c.rr_wet, wet) : 0.0) << '\n';
      }
    }
  }

  // --- 2. rolling resistance ----------------------------------------------------------------
  void ApplyRollingResistance(gz::sim::EntityComponentManager & ecm, double t)
  {
    if (!rolling_resistance_ || robot_model_.empty()) {
      return;
    }
    if (robot_link_ == gz::sim::kNullEntity) {
      robot_link_ = FindLink(ecm, robot_model_, robot_link_name_);
      if (robot_link_ == gz::sim::kNullEntity) {
        return;
      }
      gz::sim::Link(robot_link_).EnableVelocityChecks(ecm, true);
      gzmsg << "[TerrainDynamics] rolling resistance on " << robot_model_ << "::"
            << robot_link_name_ << "\n";
    }
    gz::sim::Link link(robot_link_);
    const auto vel = link.WorldLinearVelocity(ecm);
    if (!vel) {
      return;
    }
    const double vx = vel->X();
    const double vy = vel->Y();
    const double v = std::hypot(vx, vy);
    if (v < 1e-4) {
      return;
    }
    const auto pos = gz::sim::worldPose(robot_link_, ecm).Pos();
    const auto & c = classes_[ClassAt(pos.X(), pos.Y())];
    const double rr = Lerp(c.rr_dry, c.rr_wet, WetnessAt(pos.X(), pos.Y(), t));
    // Full force above 5 cm/s, fading to zero at rest so it never pushes the robot backwards.
    const double mag = rr * robot_mass_ * kGravity * std::min(1.0, v / 0.05);
    link.AddWorldForce(ecm, gz::math::Vector3d(-mag * vx / v, -mag * vy / v, 0.0));
  }

  // --- 3. agents ----------------------------------------------------------------------------
  void UpdateAgents(gz::sim::EntityComponentManager & ecm, double t, double dt, bool log_now)
  {
    UpdateRobotState(ecm, dt);
    for (auto & a : agents_) {
      if (a.entity == gz::sim::kNullEntity) {
        a.entity = ecm.EntityByComponents(
          gz::sim::components::Model(), gz::sim::components::Name(a.name));
        if (a.entity == gz::sim::kNullEntity) {
          continue;
        }
      }
      if (!a.placed) {
        a.z = heightmap_.Height(a.x, a.y);  // start height (also used when not following)
      }
      if (dt > 0.0) {
        StepAgent(a, t, dt);
      }

      const double ground = heightmap_.Height(a.x, a.y);
      const double z = follow_terrain_ ? ground : a.z;
      double roll = 0.0, pitch = 0.0;
      if (a.vehicle && follow_terrain_ && heightmap_.valid) {
        const double cx = std::cos(a.yaw), sy = std::sin(a.yaw);
        pitch = -std::atan(heightmap_.Grade(a.x, a.y, cx, sy));   // nose up = negative pitch
        roll = std::atan(heightmap_.Grade(a.x, a.y, -sy, cx));    // left side up = positive
      }
      if (dt > 0.0 || !a.placed) {
        gz::sim::Model(a.entity).SetWorldPoseCmd(
          ecm, gz::math::Pose3d(a.x, a.y, z, roll, pitch, a.yaw));
        a.placed = true;
      }

      if (log_now && agent_log_.is_open()) {
        const int cls = ClassAt(a.x, a.y);
        agent_log_ << t << ',' << a.name << ',' << (a.vehicle ? "vehicle" : "pedestrian") << ','
                   << a.x << ',' << a.y << ',' << z << ',' << a.yaw << ',' << a.cur_speed
                   << ',' << classes_[cls].name << ',' << WetnessAt(a.x, a.y, t)
                   << ',' << a.heading << ',' << a.int_speed << '\n';
      }
    }
  }

  double SpeedFactor(const Agent & a, double t) const
  {
    double f = 1.0;
    if (speed_from_terrain_) {
      const auto & c = classes_[ClassAt(a.x, a.y)];
      const double wet = WetnessAt(a.x, a.y, t);
      f *= a.vehicle ? Lerp(c.veh_dry, c.veh_wet, wet) : Lerp(c.ped_dry, c.ped_wet, wet);
      if (heightmap_.valid) {
        // Uphill slows agents (no speed-up downhill); vehicles are more grade-sensitive.
        const double grade = heightmap_.Grade(a.x, a.y, std::cos(a.heading), std::sin(a.heading));
        const double k = a.vehicle ? 2.0 : 1.5;
        f *= std::max(0.3, 1.0 - k * std::max(0.0, grade));
      }
    }
    return f;
  }

  void StepAgent(Agent & a, double t, double dt)
  {
    if (a.motion == Agent::Motion::kWaypoints && !a.waypoints.empty()) {
      if (std::hypot(a.waypoints[a.wp].first - a.x, a.waypoints[a.wp].second - a.y) < 0.3) {
        a.wp = (a.wp + 1) % a.waypoints.size();
      }
      a.heading = std::atan2(a.waypoints[a.wp].second - a.y, a.waypoints[a.wp].first - a.x);
    } else if (a.motion == Agent::Motion::kRandomWalk && t >= a.next_turn_t) {
      a.heading += a.turn_sigma * a.normal(a.rng);
      a.next_turn_t = t + 1.0;
    }

    const double speed = a.speed * SpeedFactor(a, t);
    double step = speed * dt;
    if (a.motion == Agent::Motion::kWaypoints && !a.waypoints.empty()) {
      step = std::min(step, std::hypot(a.waypoints[a.wp].first - a.x,
                                       a.waypoints[a.wp].second - a.y));
    }
    double vx = std::cos(a.heading) * step / dt;
    double vy = std::sin(a.heading) * step / dt;
    a.int_speed = step / dt;
    if (react_.enabled && robot_.valid) {
      React(a, speed, vx, vy);
    }
    a.x += vx * dt;
    a.y += vy * dt;
    a.cur_speed = std::hypot(vx, vy);
    a.yaw = a.cur_speed > 0.05 ? std::atan2(vy, vx) :
      (react_.enabled ? a.yaw : a.heading);

    // Stay inside the map: reflect off the bounds.
    if (std::abs(a.x) > bounds_) {
      a.x = std::copysign(bounds_, a.x);
      a.heading = M_PI - a.heading;
    }
    if (std::abs(a.y) > bounds_) {
      a.y = std::copysign(bounds_, a.y);
      a.heading = -a.heading;
    }
  }

  // Ground-truth robot position and (smoothed, finite-difference) velocity, for <reaction>.
  void UpdateRobotState(gz::sim::EntityComponentManager & ecm, double dt)
  {
    if (!react_.enabled) {
      return;
    }
    if (robot_body_ == gz::sim::kNullEntity) {
      robot_body_ = FindLink(ecm, robot_model_, robot_link_name_);
      if (robot_body_ == gz::sim::kNullEntity) {
        return;
      }
    }
    const auto pos = gz::sim::worldPose(robot_body_, ecm).Pos();
    if (robot_.valid && dt > 0.0) {
      const double k = std::min(1.0, dt / 0.1);   // ~0.1 s smoothing
      robot_.vx += k * ((pos.X() - robot_.x) / dt - robot_.vx);
      robot_.vy += k * ((pos.Y() - robot_.y) / dt - robot_.vy);
    }
    robot_.x = pos.X();
    robot_.y = pos.Y();
    robot_.valid = true;
  }

  void React(const Agent & a, double speed, double & vx, double & vy) const
  {
    const double relx = a.x - robot_.x, rely = a.y - robot_.y;
    const double d = std::hypot(relx, rely);
    if (d >= react_.range || d < 1e-6) {
      return;
    }
    const double ux = -relx / d, uy = -rely / d;           // agent -> robot
    const double hx = std::cos(a.heading), hy = std::sin(a.heading);
    if (hx * ux + hy * uy < react_.cos_half_fov) {
      return;                                              // robot behind the agent: unseen
    }
    if (a.vehicle) {
      const double along = hx * (-relx) + hy * (-rely);
      const double lat = std::abs(hx * (-rely) - hy * (-relx));
      if (along > 0.0 && lat < react_.veh_lat) {
        const double f = std::clamp((along - 1.0) / 2.0, 0.0, 1.0);
        vx *= f;
        vy *= f;
      }
      return;
    }
    const double rvx = vx - robot_.vx, rvy = vy - robot_.vy;
    const double v2 = rvx * rvx + rvy * rvy;
    const double tca = v2 < 1e-6 ? 0.0 :
      std::clamp(-(relx * rvx + rely * rvy) / v2, 0.0, react_.horizon);
    const double pcx = relx + rvx * tca, pcy = rely + rvy * tca;
    const double dc = std::hypot(pcx, pcy);
    if (dc < react_.clearance) {
      double nx = -hy, ny = hx;
      if (dc > 1e-3) {
        nx = pcx / dc;
        ny = pcy / dc;
      }
      const double k = react_.gain * (react_.clearance - dc) / std::max(tca, 0.5);
      vx += k * nx;
      vy += k * ny;
      const double n = std::hypot(vx, vy), cap = 1.2 * speed;
      if (n > cap) {
        vx *= cap / n;
        vy *= cap / n;
      }
    }
    if (d < react_.clearance + 0.3) {                      // never keep walking into it
      const double c = vx * ux + vy * uy;
      if (c > 0.0) {
        vx -= c * ux;
        vy -= c * uy;
      }
    }
  }

  // --- 4. visual overlay (GUI only) -------------------------------------------------------
  static constexpr int kWetLevels = 10;  // wetness drawn in steps of 0.1

  void BuildOverlayGrid()
  {
    auto & o = overlay_;
    if (heightmap_.valid) {
      o.half = std::min(o.half, heightmap_.spacing * (heightmap_.n - 1) / 2.0);
    }
    o.nx = std::max(1, static_cast<int>(std::floor(2.0 * o.half / o.cell)));
    o.x0 = -0.5 * o.nx * o.cell;
    const int nv = o.nx + 1;
    // Vertex height: highest ground within half a cell, so the flat triangles stay above
    // the bumps between vertices; plus a small lift against z-fighting.
    o.z.assign(static_cast<size_t>(nv) * nv, 0.0f);
    for (int j = 0; j < nv; ++j) {
      for (int i = 0; i < nv; ++i) {
        const double x = o.x0 + i * o.cell;
        const double y = o.x0 + j * o.cell;
        double h = -1e9;
        for (int a = -2; a <= 2; ++a) {
          for (int b = -2; b <= 2; ++b) {
            h = std::max(h, heightmap_.Height(x + 0.25 * a * o.cell, y + 0.25 * b * o.cell));
          }
        }
        o.z[static_cast<size_t>(j) * nv + i] = static_cast<float>(h + o.lift);
      }
    }
    o.cls.resize(static_cast<size_t>(o.nx) * o.nx);
    o.level.assign(o.cls.size(), -1);
    for (int j = 0; j < o.nx; ++j) {
      for (int i = 0; i < o.nx; ++i) {
        o.cls[static_cast<size_t>(j) * o.nx + i] = ClassAt(CellX(i), CellX(j));
      }
    }
  }

  double CellX(int i) const {return overlay_.x0 + (i + 0.5) * overlay_.cell;}

  void UpdateOverlay(double t)
  {
    auto & o = overlay_;
    const auto now = std::chrono::steady_clock::now();
    if (now < o.next_tick) {
      return;
    }
    o.next_tick = now + std::chrono::milliseconds(250);

    // Is a GUI listening? When one appears, send the patches shortly after (its scene may
    // still be loading) and once more a few seconds later.
    if (now >= o.next_gui_check) {
      o.next_gui_check = now + std::chrono::seconds(1);
      std::vector<gz::transport::ServicePublisher> pubs;
      const bool gui = node_.ServiceInfo("/marker", pubs) && !pubs.empty();
      if (gui && !o.gui) {
        o.resends = {now + std::chrono::seconds(1), now + std::chrono::seconds(4)};
      }
      if (!gui) {
        o.live.clear();
      }
      o.gui = gui;
    }
    if (!o.gui) {
      return;
    }

    bool dirty = false;
    for (int j = 0; j < o.nx; ++j) {
      for (int i = 0; i < o.nx; ++i) {
        const auto k = static_cast<size_t>(j) * o.nx + i;
        const int lvl = static_cast<int>(std::lround(WetnessAt(CellX(i), CellX(j), t) * kWetLevels));
        if (lvl != o.level[k]) {
          o.level[k] = lvl;
          dirty = true;
        }
      }
    }
    bool resend = false;
    while (!o.resends.empty() && now >= o.resends.front()) {
      o.resends.erase(o.resends.begin());
      resend = true;
    }
    if (resend) {
      PublishGrid();
    }
    if (dirty || resend) {
      PublishOverlay();
    }
  }

  // Height of the overlay surface at (x, y): bilinear in the vertex heights.
  double OverlayZ(double x, double y) const
  {
    const auto & o = overlay_;
    const int nv = o.nx + 1;
    const double u = std::clamp((x - o.x0) / o.cell, 0.0, o.nx - 1e-9);
    const double v = std::clamp((y - o.x0) / o.cell, 0.0, o.nx - 1e-9);
    const int i = static_cast<int>(u);
    const int j = static_cast<int>(v);
    const double fu = u - i, fv = v - j;
    auto z = [&](int a, int b) {return static_cast<double>(o.z[static_cast<size_t>(b) * nv + a]);};
    return (1 - fv) * ((1 - fu) * z(i, j) + fu * z(i + 1, j)) +
           fv * ((1 - fu) * z(i, j + 1) + fu * z(i + 1, j + 1));
  }

  // Grid lines every `grid` metres (through the origin), draped over the patches.
  void PublishGrid()
  {
    const auto & o = overlay_;
    if (o.grid <= 0.0) {
      return;
    }
    gz::msgs::Marker m;
    m.set_ns("dupe_sim_grid");
    m.set_id(1);
    m.set_action(gz::msgs::Marker::ADD_MODIFY);
    m.set_type(gz::msgs::Marker::LINE_LIST);
    m.set_visibility(gz::msgs::Marker::GUI);
    m.mutable_pose()->mutable_orientation()->set_w(1.0);
    m.mutable_scale()->set_x(1.0);
    m.mutable_scale()->set_y(1.0);
    m.mutable_scale()->set_z(1.0);
    const double grey[3] = {0.15, 0.15, 0.15};
    SetColour(m.mutable_material()->mutable_ambient(), grey, 1.0, 0.6);
    SetColour(m.mutable_material()->mutable_diffuse(), grey, 1.0, 0.6);
    SetColour(m.mutable_material()->mutable_emissive(), grey, 1.0, 0.6);

    const double lo = o.x0, hi = o.x0 + o.nx * o.cell;
    const int kmax = static_cast<int>(std::floor(-lo / o.grid));
    for (int k = -kmax; k <= kmax; ++k) {
      const double c = k * o.grid;
      for (int axis = 0; axis < 2; ++axis) {  // 0: line along y at x = c; 1: along x at y = c
        for (double s0 = lo; s0 < hi - 1e-9; s0 += o.cell) {
          const double s1 = std::min(hi, s0 + o.cell);
          for (const double s : {s0, s1}) {
            const double x = axis == 0 ? c : s;
            const double y = axis == 0 ? s : c;
            auto * p = m.add_point();
            p->set_x(x);
            p->set_y(y);
            p->set_z(OverlayZ(x, y) + 0.02);
          }
        }
      }
    }
    node_.Request("/marker", m);
  }

  // One translucent triangle-list marker per (class, wetness step) present on the map.
  void PublishOverlay()
  {
    auto & o = overlay_;
    std::map<int, std::vector<int>> groups;  // key -> cell indices
    for (size_t k = 0; k < o.cls.size(); ++k) {
      groups[o.cls[k] * (kWetLevels + 1) + std::max(0, o.level[k])].push_back(static_cast<int>(k));
    }
    const int nv = o.nx + 1;
    std::set<int> now_live;
    for (const auto & [key, cells] : groups) {
      const auto & c = classes_[key / (kWetLevels + 1)];
      const double wet = static_cast<double>(key % (kWetLevels + 1)) / kWetLevels;
      const double dark = 1.0 - 0.55 * wet;                  // wet ground is darker ...
      const double alpha = std::min(1.0, o.alpha + 0.25 * wet);  // ... and more saturated

      gz::msgs::Marker m;
      m.set_ns("dupe_sim_terrain");
      m.set_id(key + 1);
      m.set_action(gz::msgs::Marker::ADD_MODIFY);
      m.set_type(gz::msgs::Marker::TRIANGLE_LIST);
      m.set_visibility(gz::msgs::Marker::GUI);
      m.mutable_pose()->mutable_orientation()->set_w(1.0);
      m.mutable_scale()->set_x(1.0);
      m.mutable_scale()->set_y(1.0);
      m.mutable_scale()->set_z(1.0);
      auto * mat = m.mutable_material();
      SetColour(mat->mutable_ambient(), c.rgb, dark, alpha);
      SetColour(mat->mutable_diffuse(), c.rgb, dark, alpha);
      SetColour(mat->mutable_emissive(), c.rgb, 0.25 * dark, alpha);
      for (const int k : cells) {
        const int i = k % o.nx;
        const int j = k / o.nx;
        auto vert = [&](int di, int dj) {
          auto * p = m.add_point();
          p->set_x(o.x0 + (i + di) * o.cell);
          p->set_y(o.x0 + (j + dj) * o.cell);
          p->set_z(o.z[static_cast<size_t>(j + dj) * nv + (i + di)]);
        };
        vert(0, 0); vert(1, 0); vert(1, 1);  // counter-clockwise seen from above
        vert(0, 0); vert(1, 1); vert(0, 1);
      }
      node_.Request("/marker", m);
      now_live.insert(key + 1);
    }
    for (const int id : o.live) {  // groups that disappeared (e.g. dry step of a wet class)
      if (!now_live.count(id)) {
        gz::msgs::Marker m;
        m.set_ns("dupe_sim_terrain");
        m.set_id(id);
        m.set_action(gz::msgs::Marker::DELETE_MARKER);
        node_.Request("/marker", m);
      }
    }
    o.live = now_live;
  }

  static void SetColour(gz::msgs::Color * col, const double rgb[3], double k, double a)
  {
    col->set_r(static_cast<float>(rgb[0] * k));
    col->set_g(static_cast<float>(rgb[1] * k));
    col->set_b(static_cast<float>(rgb[2] * k));
    col->set_a(static_cast<float>(a));
  }

  // --- parsing helpers -----------------------------------------------------------------------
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

  static Agent ParseAgent(const sdf::ElementPtr & e)
  {
    Agent a;
    a.name = e->Get<std::string>("name", "agent").first;
    a.vehicle = e->Get<std::string>("type", "pedestrian").first == "vehicle";
    const auto motion = e->Get<std::string>("motion", "waypoints").first;
    a.motion = motion == "constant_velocity" ? Agent::Motion::kConstantVelocity :
      motion == "random_walk" ? Agent::Motion::kRandomWalk : Agent::Motion::kWaypoints;
    a.speed = e->Get<double>("speed", 1.0).first;
    a.x = e->Get<double>("x", 0.0).first;
    a.y = e->Get<double>("y", 0.0).first;
    a.heading = e->Get<double>("heading_deg", 0.0).first * M_PI / 180.0;
    a.yaw = a.heading;
    a.turn_sigma = e->Get<double>("turn_sigma_deg", 40.0).first * M_PI / 180.0;
    a.rng.seed(static_cast<uint32_t>(e->Get<int>("seed", 0).first));

    // "x y; x y; ..." -> waypoints; the agent starts at the first one.
    std::stringstream ss(e->Get<std::string>("waypoints", "").first);
    std::string item;
    while (std::getline(ss, item, ';')) {
      std::stringstream p(item);
      double wx, wy;
      if (p >> wx >> wy) {
        a.waypoints.emplace_back(wx, wy);
      }
    }
    if (a.motion == Agent::Motion::kWaypoints && !a.waypoints.empty()) {
      a.x = a.waypoints.front().first;
      a.y = a.waypoints.front().second;
      a.wp = a.waypoints.size() > 1 ? 1 : 0;
    }
    return a;
  }

  static bool SplitScoped(const std::string & scoped, std::string & model, std::string & link)
  {
    const auto sep = scoped.find("::");
    if (sep == std::string::npos) {
      gzerr << "[TerrainDynamics] '" << scoped << "' must be <model>::<link>\n";
      return false;
    }
    model = scoped.substr(0, sep);
    link = scoped.substr(sep + 2);
    return true;
  }

  static gz::sim::Entity FindLink(
    gz::sim::EntityComponentManager & ecm, const std::string & model, const std::string & link)
  {
    const auto model_entity = ecm.EntityByComponents(
      gz::sim::components::Model(), gz::sim::components::Name(model));
    if (model_entity == gz::sim::kNullEntity) {
      return gz::sim::kNullEntity;
    }
    const auto entity = gz::sim::Model(model_entity).LinkByName(ecm, link);
    if (entity != gz::sim::kNullEntity) {
      gzmsg << "[TerrainDynamics] controlling " << model << "::" << link << "\n";
    }
    return entity;
  }

  static void OpenLog(const std::string & path, std::ofstream & out, const char * header)
  {
    if (path.empty()) {
      return;
    }
    out.open(path);
    if (out) {
      out << header << '\n' << std::fixed << std::setprecision(5);
    } else {
      gzerr << "[TerrainDynamics] cannot open log file " << path << "\n";
    }
  }

  // --- state ----------------------------------------------------------------------------------
  bool enabled_{false};
  std::vector<TerrainClass> classes_;
  int base_class_{0};
  std::vector<Region> regions_;
  std::vector<WetnessEvent> events_;
  std::vector<Wheel> wheels_;

  std::string robot_model_, robot_link_name_;
  gz::sim::Entity robot_link_{gz::sim::kNullEntity};
  double robot_mass_{12.5};
  bool rolling_resistance_{true};

  Heightmap heightmap_;
  std::vector<Agent> agents_;
  bool follow_terrain_{true};
  bool speed_from_terrain_{true};
  double bounds_{28.0};
  struct Reaction
  {
    bool enabled{false};
    double range{4.0}, clearance{1.2}, horizon{3.0}, gain{1.0}, cos_half_fov{-0.17}, veh_lat{1.0};
  } react_;
  struct RobotState
  {
    bool valid{false};
    double x{0}, y{0}, vx{0}, vy{0};
  } robot_;
  gz::sim::Entity robot_body_{gz::sim::kNullEntity};

  std::ofstream log_, agent_log_;
  double log_period_{0.02};
  double last_log_t_{-1e9};
  size_t log_count_{0};

  struct Overlay
  {
    bool enabled{false};
    double cell{0.5}, lift{0.03}, alpha{0.45}, half{32.0}, grid{4.0};
    int nx{0};
    double x0{0};
    std::vector<float> z;     // vertex heights, (nx+1)^2
    std::vector<int> cls;     // class per cell
    std::vector<int> level;   // wetness step per cell (last drawn)
    bool gui{false};
    std::set<int> live;       // marker ids currently drawn
    std::vector<std::chrono::steady_clock::time_point> resends;
    std::chrono::steady_clock::time_point next_tick{}, next_gui_check{};
  } overlay_;
  gz::transport::Node node_;
};

}  // namespace dupe_sim

GZ_ADD_PLUGIN(
  dupe_sim::TerrainDynamics,
  gz::sim::System,
  dupe_sim::TerrainDynamics::ISystemConfigure,
  dupe_sim::TerrainDynamics::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(dupe_sim::TerrainDynamics, "dupe_sim::TerrainDynamics")
