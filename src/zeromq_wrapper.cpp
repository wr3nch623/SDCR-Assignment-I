#include <iostream>
#include <stdlib.h>
#include <vector>

#include "RemoteAPIClient.h"

class SimulatorWrapper {

  static void connect() {}
};

int main(int argc, char *argv[]) {

  RemoteAPIClient client;
  auto sim = client.getObject().sim();

  sim.setStepping(true);
  std::cout << "Sim before : " << client.getObject().sim().getSimulationState()
            << std::endl;

  sim.startSimulation();

  std::cout << "Sim after : " << client.getObject().sim().getSimulationState()
            << std::endl;

  const auto sensor = sim.getObject("/mounting_to_wrench");
  // int i = 0;
  // int res = 0;
  // std::vector<int> states;

  // do {
  //   res = sim.getObjects(i, sim.sceneobject_joint);
  //   i++;
  //   std::cout << "sim obj id : " << res << std::endl;
  // } while (res != -1);

  // std::cout << "out" << std::endl;
  std::string link = "/shoulder_pan_joint";
  int linkID = sim.getObject(link);

  std::cout << linkID << std::endl;
  std::cout << sim.getJointPosition(linkID) << std::endl;
  sim.setJointTargetPosition(linkID, 0);
  
  
  
  double t = 0.0;
  double simSteate = 0;
  double forceSensor = 0;
  do {
    t = sim.getSimulationTime();
    simSteate = sim.getSimulationState();

    sim.step();

    const auto [status, force, torque] = sim.readForceSensor(sensor);
    printf("Simulation time: %.2f [s], Simulation state: %.02f [smth]\n", t,
           simSteate);
    if (status > 0 && (status & 1) != 0) {
      std::cout << "Force Z: " << force[2] << " N\n"
                << "Torque Z: " << torque[2] << " N*m\n";
    }
  } while (t < 3.0);
  sim.stopSimulation();

  return 0;
}