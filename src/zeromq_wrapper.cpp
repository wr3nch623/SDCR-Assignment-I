#include <iostream>
#include <stdlib.h>

#include "RemoteAPIClient.h"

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