/*
 * Exercise 3 - ID: <your ID here>
 */
#ifndef CONTROLLER_BUG1_HPP
#define CONTROLLER_BUG1_HPP

#include <argos3/core/control_interface/ci_controller.h>
#include <argos3/core/utility/math/vector2.h>
#include <argos3/plugins/robots/pi-puck/control_interface/ci_pipuck_differential_drive_actuator.h>
#include <argos3/plugins/robots/pi-puck/control_interface/ci_pipuck_color_leds_actuator.h>
#include <argos3/plugins/robots/pi-puck/control_interface/ci_pipuck_rangefinders_sensor.h>
#include <argos3/plugins/robots/pi-puck/control_interface/ci_pipuck_system_sensor.h>

#include "beacons.hpp"

namespace argos {

   /* Bug1. The two beacons arrive through CBeaconsEquipped: Beacons()[0] and Beacons()[1] */
   class ControllerBug1 : public CCI_Controller, public CBeaconsEquipped {

   public:

      void Init(TConfigurationNode& t_tree) override;

      void ControlStep() override;

   private:

      /* Actuators */
      CCI_PiPuckDifferentialDriveActuator* m_pcWheels = nullptr;
      CCI_PiPuckColorLEDsActuator* m_pcColoredLEDs = nullptr;

      /* Sensors */
      CCI_PiPuckRangefindersSensor* m_pcRangefinders = nullptr;
      CCI_PiPuckSystemSensor* m_pcSystem = nullptr;
   };
}

#endif
