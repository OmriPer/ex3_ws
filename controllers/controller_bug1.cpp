/*
 * Exercise 3 - ID: <your ID here>
 */
#include "controller_bug1.hpp"

namespace argos {

   /****************************************/
   /****************************************/

   void ControllerBug1::Init(TConfigurationNode& t_tree) {
      /* Get the actuators and sensors */
      m_pcWheels = GetActuator<CCI_PiPuckDifferentialDriveActuator>("pipuck_differential_drive");
      m_pcColoredLEDs = GetActuator<CCI_PiPuckColorLEDsActuator>("pipuck_leds");
      m_pcRangefinders = GetSensor<CCI_PiPuckRangefindersSensor>("pipuck_rangefinders");
      m_pcSystem = GetSensor<CCI_PiPuckSystemSensor>("pipuck_system");

      /* your Init code here */
   }

   /****************************************/
   /****************************************/

   void ControllerBug1::ControlStep() {
      /* the two beacons: Beacons()[0] and Beacons()[1], each with .Distance (m) and .Bearing */

      /* your ControlStep code here */
   }

   /****************************************/
   /****************************************/

   REGISTER_CONTROLLER(ControllerBug1, "controller_bug1");
}
