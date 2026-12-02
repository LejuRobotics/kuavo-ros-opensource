#include <kuavo_msgs/vr_hand_session_gate.h>
#include <atomic>
#include <cassert>
#include <chrono>
#include <fstream>
#include <future>
#include <iostream>
#include <sstream>
#include <thread>

int main(int argc, char** argv) {
  using namespace std::chrono;
  kuavo::VrHandSessionGate gate;
  std::string message;
  int target = 7;
  assert(!gate.submit("S1", [&] { target = 0; }));
  assert(gate.submit("", [&] { target = 93; }));
  assert(gate.set("S1", true, message));
  assert(gate.set("S1", true, message));
  assert(!gate.set("S2", true, message));
  assert(!gate.submit("", [&] { target = 0; }));
  assert(!gate.submit("S2", [&] { target = 0; }));
  assert(target == 93);

  // Pause an actual submission inside the critical section. ACK MUST wait.
  std::promise<void> inside, release, revoking;
  auto release_future = release.get_future().share();
  auto callback = std::async(std::launch::async, [&] {
    return gate.submit("S1", [&] { inside.set_value(); release_future.wait(); target = 41; });
  });
  inside.get_future().wait();
  auto revoke = std::async(std::launch::async, [&] {
    revoking.set_value(); return gate.set("S1", false, message);
  });
  revoking.get_future().wait();
  assert(revoke.wait_for(milliseconds(30)) == std::future_status::timeout);
  release.set_value();
  assert(callback.get());
  assert(revoke.get());
  assert(target == 41);  // Revocation holds target; never opens fingers.
  assert(!gate.submit("S1", [&] { target = 0; }));
  assert(gate.set("S1", false, message));
  assert(!gate.set("S1", true, message));  // Late activation cannot revive it.
  assert(gate.set("S2", true, message));
  assert(!gate.set("S1", false, message));
  assert(!gate.submit("S1", [&] { target = 0; }));
  assert(gate.submit("S2", [&] { target = 55; }));
  assert(target == 55);
  assert(gate.set("S2", false, message));

  // Competing publishers after ACK: all ordinary frames, zero old VR frames.
  std::atomic<int> ordinary{0}, vr{0};
  auto a = std::thread([&] { for (int i=0; i<10000; ++i)
    gate.submit("", [&] { ++ordinary; }); });
  auto b = std::thread([&] { for (int i=0; i<10000; ++i)
    gate.submit("S1", [&] { ++vr; }); });
  a.join(); b.join();
  assert(ordinary == 10000 && vr == 0);

  // Replay original source ordering/targets, starting at G12 stance handover.
  assert(argc == 2);
  std::ifstream input(argv[1]);
  assert(input.good());
  std::string line;
  int old_vr = 0, action = 0, accepted_vr = 0;
  while (std::getline(input, line)) {
    std::istringstream row(line);
    std::string source;
    int right0;
    row >> source >> right0;
    bool accepted = gate.submit(source == "VR" ? "S1" : "", [&] { target = right0; });
    if (source == "VR") { ++old_vr; accepted_vr += accepted; }
    else { ++action; assert(accepted); assert(target == right0); }
  }
  assert(old_vr > 800 && action > 1500 && accepted_vr == 0);
  std::cout << "PASS: serialized ACK, old/new session isolation, 20000 concurrent frames; replay "
            << old_vr << " old VR frames rejected, " << action << " action frames accepted\n";
}
