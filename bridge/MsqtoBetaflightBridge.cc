// MsqtoBetaflightBridge: Gazebo model plugin that connects the simulated drone
// to Betaflight SITL (pinned commit 4fc1520c5a5d). Gazebo 10 (Jetty), Linux.
//
// Gazebo calls this plugin every 1 ms physics step:
//   PreUpdate  (before physics): read Betaflight's 4 motor commands (UDP 9002,
//              4 floats 0..1, BF order RR,FR,RL,FL), scale to rotor speed targets
//              (0..max_rot_velocity rad/s) and hand them to the 4 MulticopterMotorModel
//              plugins through the model's Actuators component. Stale (>0.25 s),
//              paused or rewound -> all targets 0.
//   PostUpdate (after physics): turn the body's true motion into what an IMU
//              would measure (gyro, accelerometer = specific force, attitude) plus a
//              fake GPS/baro position, and store it. Every 5 ms of sim time also send
//              ground truth to the Python outer loop (UDP 9005) -- this plays the role
//              of an indoor motion-capture system.
// A separate thread sends the stored sensor packet to Betaflight (UDP 9003) at
// an even 1 kHz wall-clock rate with wall-clock timestamps.
//
// Packets
//   9003 -> Betaflight: 18 doubles (144 B): t, gyro[3], accel[3], quat wxyz[4],
//           vel[3], position (lon, lat, alt)[3], pressure. Axis conventions below.
//   9005 -> outer loop: '<14d' = t, position ENU (3), velocity ENU (3),
//           attitude quaternion w,x,y,z (FLU body -> ENU world), body rates FLU (3).
//
// History (details in docs/1_how_it_works.md):
//   v2  sensor packets paced at 1 kHz wall clock. Betaflight SITL rescales its
//       clock from the timestamp spacing of every packet, so bursty packets
//       destabilised it.
//   v3  yaw gyro sent as +FLU z. The FRD sign (-FLU z) gave Betaflight's yaw loop
//       positive feedback with this model's motor directions (drone spun up).
//       Added ground truth on UDP 9005.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cerrno>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <gz/common/Console.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Actuators.hh>
#include <gz/sim/components/Gravity.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <sdf/Element.hh>

namespace msqto {
struct StatePacket {
  double timestamp;
  double gyro[3];
  double accel[3];
  double quaternion[4];
  double velocity[3];
  double position[3];
  double pressure;
};
static_assert(sizeof(StatePacket) == 144);
static_assert(sizeof(float) == 4);

class Bridge final : public gz::sim::System,
                     public gz::sim::ISystemConfigure,
                     public gz::sim::ISystemPreUpdate,
                     public gz::sim::ISystemPostUpdate {
 public:
  ~Bridge() override {
    running = false;
    if (sender.joinable()) sender.join();
    if (fd >= 0) ::close(fd);
  }
  void Configure(const gz::sim::Entity &entity,
      const std::shared_ptr<const sdf::Element> &sdf,
      gz::sim::EntityComponentManager &ecm,
      gz::sim::EventManager &) override {
    model = gz::sim::Model(entity);
    body = gz::sim::Link(model.LinkByName(ecm, "base_link"));
    if (!body.Valid(ecm)) { gzerr << "[MSQTO] Missing base_link\n"; return; }
    auto cfg = sdf->Clone();
    if (cfg->HasElement("enable_actuation"))
      enable = cfg->Get<bool>("enable_actuation");
    if (cfg->HasElement("max_rot_velocity"))
      maxSpeed = cfg->Get<double>("max_rot_velocity");
    if (cfg->HasElement("fdm_rate_hz"))
      fdmRateHz = cfg->Get<double>("fdm_rate_hz");
    if (!(maxSpeed > 0 && std::isfinite(maxSpeed))) return;
    if (!(fdmRateHz >= 50 && fdmRateHz <= 4000)) fdmRateHz = 1000;
    body.EnableVelocityChecks(ecm);
    body.EnableAccelerationChecks(ecm);
    const auto g = ecm.Component<gz::sim::components::Gravity>(gz::sim::worldEntity(ecm));
    if (!g) { gzerr << "[MSQTO] Missing world gravity\n"; return; }
    gravity = g->Data();
    for (int i = 0; i < 4; ++i) {
      joints[i] = model.JointByName(ecm, "rotor_" + std::to_string(i) + "_joint");
      if (joints[i] == gz::sim::kNullEntity) {
        gzerr << "[MSQTO] Missing rotor joint " << i << "\n"; return;
      }
      if (!ecm.Component<gz::sim::components::JointVelocity>(joints[i]))
        ecm.CreateComponent(joints[i], gz::sim::components::JointVelocity());
    }
    gz::msgs::Actuators zero;
    for (int i = 0; i < 4; ++i) zero.add_velocity(0);
    if (!ecm.Component<gz::sim::components::Actuators>(entity))
      ecm.CreateComponent(entity, gz::sim::components::Actuators(zero));
    else ecm.SetComponentData<gz::sim::components::Actuators>(entity, zero);
    fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_port = htons(9002);
    local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (fd < 0 || ::bind(fd, reinterpret_cast<sockaddr *>(&local), sizeof(local)) < 0) {
      gzerr << "[MSQTO] Cannot bind UDP 9002: " << std::strerror(errno)
            << "; close other bridges first\n";
      return;
    }
    destination = local;
    destination.sin_port = htons(9003);
    truthDestination = local;
    truthDestination.sin_port = htons(9005);
    ready = true;
    running = true;
    sender = std::thread([this] { SenderLoop(); });
    gzmsg << "[MSQTO] Bridge v3 ready; 144-byte FDM paced at " << fdmRateHz
          << " Hz wall clock; truth on UDP 9005 at 200 Hz; yaw gyro +FLU z; actuation=" << enable
          << "; maxSpeed=" << maxSpeed << " rad/s\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &info,
                 gz::sim::EntityComponentManager &ecm) override {
    if (!ready) return;
    // Drain queued motor datagrams, accepting only finite [0,1] quad outputs.
    // MSG_TRUNC makes oversized datagrams detectable instead of silently truncating.
    for (int k = 0; k < 128; ++k) {
      std::array<float, 4> packet{};
      const auto n = ::recv(fd, packet.data(), sizeof(packet), MSG_TRUNC);
      if (n < 0) break;
      bool valid = n == sizeof(packet);
      for (float v : packet)
        valid = valid && std::isfinite(v) && v >= 0 && v <= 1;
      if (!valid) { ++badPackets; continue; }
      command = packet;
      lastRx = std::chrono::steady_clock::now();
      ++received;
    }
    const double sim = std::chrono::duration<double>(info.simTime).count();
    if (sim < lastSim || info.paused) {
      command.fill(0);
      lastRx = {};
    }
    lastSim = sim;
    const bool fresh = lastRx.time_since_epoch().count() != 0 &&
      std::chrono::duration<double>(std::chrono::steady_clock::now() - lastRx).count() < 0.25;
    gz::msgs::Actuators actuators;
    // Custom FLU layout: BF RR,FR,RL,FL -> model rotors 1,2,3,0.
    const int bfForRotor[4] = {3, 0, 1, 2};
    for (int r = 0; r < 4; ++r) {
      targets[r] = enable && fresh && !info.paused ? maxSpeed * command[bfForRotor[r]] : 0;
      actuators.add_velocity(targets[r]);
    }
    ecm.SetComponentData<gz::sim::components::Actuators>(model.Entity(), actuators);
  }

  void PostUpdate(const gz::sim::UpdateInfo &info,
                  const gz::sim::EntityComponentManager &ecm) override {
    if (!ready || info.paused) return;
    const auto pose = body.WorldPose(ecm);
    const auto velocity = body.WorldLinearVelocity(ecm);
    const auto angular = body.WorldAngularVelocity(ecm);
    const auto acceleration = body.WorldLinearAcceleration(ecm);
    if (!pose || !velocity || !angular || !acceleration) {
      if (!warned) { gzerr << "[MSQTO] Waiting for link pose/velocity/acceleration\n"; warned = true; }
      return;
    }
    const auto fluGyro = pose->Rot().RotateVectorReverse(*angular);
    const auto fluSpecificForce = pose->Rot().RotateVectorReverse(*acceleration - gravity);
    StatePacket state{};
    // Sim time kept here only for logging; the sender thread overwrites the
    // timestamp with wall-clock time before transmitting (see header comment).
    state.timestamp = std::chrono::duration<double>(info.simTime).count();
    // Match the pinned SITL_GAZEBO target's FRD sensor convention.
    // Roll and pitch as the pinned SITL_GAZEBO target expects (FRD x, FRD y).
    // Yaw: +FLU z (v3). The FRD convention (-FLU z) gave Betaflight's yaw loop
    // positive feedback with this model's motor directions; see header.
    state.gyro[0] = fluGyro.X(); state.gyro[1] = -fluGyro.Y(); state.gyro[2] = fluGyro.Z();
    state.accel[0] = fluSpecificForce.X(); state.accel[1] = -fluSpecificForce.Y(); state.accel[2] = -fluSpecificForce.Z();
    const gz::math::Quaterniond flip(3.141592653589793, 0, 0);
    auto q = flip * pose->Rot() * flip.Inverse();
    q.Normalize();
    state.quaternion[0] = q.W(); state.quaternion[1] = q.X();
    state.quaternion[2] = q.Y(); state.quaternion[3] = q.Z();
    state.velocity[0] = velocity->X(); state.velocity[1] = velocity->Y(); state.velocity[2] = velocity->Z();
    // Synthetic GPS origin, NOT the lab's location. Small-area approximation.
    // This exact BF revision mirrors horizontal GPS about its first sample.
    // Pre-mirror here so resulting BF GPS agrees with ENU motion.
    constexpr double lat = 40.4635, lon = -79.51825;
    constexpr double rad = 3.141592653589793 / 180.0, earth = 6378137.0;
    state.position[0] = lon - pose->Pos().X() / (earth * std::cos(lat * rad)) / rad;
    state.position[1] = lat - pose->Pos().Y() / earth / rad;
    state.position[2] = pose->Pos().Z();
    state.pressure = 101325.0 * std::pow(std::max(0.01, 1.0 - 2.25577e-5 * state.position[2]), 5.25588);
    {
      std::lock_guard<std::mutex> guard(stateMutex);
      latest = state;
      lastStateWall = std::chrono::steady_clock::now();
      haveState = true;
    }
    // Ground truth for the outer-loop controller, every 5 ms of sim time.
    if (state.timestamp >= nextTruth || state.timestamp < lastTruth) {
      nextTruth = state.timestamp + 0.005;
      lastTruth = state.timestamp;
      const auto &rotq = pose->Rot();
      const double truth[14] = {
        state.timestamp,
        pose->Pos().X(), pose->Pos().Y(), pose->Pos().Z(),
        velocity->X(), velocity->Y(), velocity->Z(),
        rotq.W(), rotq.X(), rotq.Y(), rotq.Z(),
        fluGyro.X(), fluGyro.Y(), fluGyro.Z()};
      ::sendto(fd, truth, sizeof(truth), 0,
               reinterpret_cast<const sockaddr *>(&truthDestination), sizeof(truthDestination));
    }
    if (state.timestamp >= nextLog || state.timestamp < lastLog) {
      nextLog = state.timestamp + 1.0;
      lastLog = state.timestamp;
      std::ostringstream line;
      line << "[MSQTO] t=" << state.timestamp << " fdm=" << sent.load()
           << " motor_packets=" << received << " bad=" << badPackets
           << " gate=" << enable << " z=" << pose->Pos().Z()
           << " accel_FRD_z=" << state.accel[2] << " targets=";
      for (double v : targets) line << v << " ";
      line << "joint_rad_s=";
      for (auto j : joints) {
        const auto v = ecm.Component<gz::sim::components::JointVelocity>(j);
        if (v && !v->Data().empty()) line << v->Data()[0] << " ";
        else line << "missing ";
      }
      gzmsg << line.str() << "\n";
    }
  }

 private:
  // Sends the most recent physics state at an even wall-clock rate.
  // Stops sending if physics has not produced a state for 0.25 s (paused or
  // stalled Gazebo), so Betaflight's own 500 ms timeout logic resynchronises.
  void SenderLoop() {
    using clock = std::chrono::steady_clock;
    const auto period = std::chrono::duration_cast<clock::duration>(
        std::chrono::duration<double>(1.0 / fdmRateHz));
    const auto start = clock::now();
    auto next = start;
    while (running) {
      next += period;
      StatePacket packet{};
      bool ok = false;
      const auto now = clock::now();
      {
        std::lock_guard<std::mutex> guard(stateMutex);
        if (haveState &&
            std::chrono::duration<double>(now - lastStateWall).count() < 0.25) {
          packet = latest;
          ok = true;
        }
      }
      if (ok) {
        packet.timestamp = std::chrono::duration<double>(now - start).count();
        const auto n = ::sendto(fd, &packet, sizeof(packet), 0,
          reinterpret_cast<const sockaddr *>(&destination), sizeof(destination));
        if (n == sizeof(packet)) ++sent;
        else if (!sendWarned.exchange(true)) gzerr << "[MSQTO] FDM send failed\n";
      }
      std::this_thread::sleep_until(next);
      // If we fell far behind (machine busy), skip ahead instead of bursting.
      if (clock::now() - next > 5 * period) next = clock::now();
    }
  }

  gz::sim::Model model{gz::sim::kNullEntity};
  gz::sim::Link body{gz::sim::kNullEntity};
  std::array<gz::sim::Entity, 4> joints{};
  gz::math::Vector3d gravity{0, 0, -9.81};
  int fd = -1;
  sockaddr_in destination{};
  sockaddr_in truthDestination{};
  double nextTruth = 0, lastTruth = 0;
  bool ready = false, enable = false, warned = false;
  std::atomic<bool> sendWarned{false};
  double maxSpeed = 6000, fdmRateHz = 1000, lastSim = 0, nextLog = 0, lastLog = 0;
  std::array<float, 4> command{};
  std::array<double, 4> targets{};
  std::chrono::steady_clock::time_point lastRx{};
  unsigned long long received = 0, badPackets = 0;
  std::atomic<unsigned long long> sent{0};
  // Shared between PostUpdate (physics thread) and SenderLoop.
  std::mutex stateMutex;
  StatePacket latest{};
  bool haveState = false;
  std::chrono::steady_clock::time_point lastStateWall{};
  std::atomic<bool> running{false};
  std::thread sender;
};
}
GZ_ADD_PLUGIN(msqto::Bridge, gz::sim::System,
              gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate,
              gz::sim::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(msqto::Bridge, "msqto::BetaflightBridge")
