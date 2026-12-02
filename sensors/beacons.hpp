#ifndef EX3_BEACONS_HPP
#define EX3_BEACONS_HPP

/*
 * Exercise 3: the robot's beacon receiver. DO NOT MODIFY.
 *
 * The goal and the key each send the same radio signal. The robot receives
 * both, through walls, as a distance and a bearing, and cannot tell which
 * one is the goal and which one is the key.
 *
 * Every step, just before your ControlStep(), the referee writes the two
 * readings into your controller. Your controller gets them by inheriting
 * from CBeaconsEquipped (the starting code already does), and reads them:
 *
 *    Beacons()[i].Distance   from the centre of the robot to beacon i, in meters
 *    Beacons()[i].Bearing    the direction of beacon i, relative to the robot's
 *                            front: 0 = straight ahead, counter-clockwise positive
 *                            (left is positive), in [-pi, pi]
 *
 * for i = 0, 1. Beacon 0 is always the same beacon during a run, but which of
 * the two (goal or key) is beacon 0 is chosen at random at the start of the run.
 */

#include <argos3/core/utility/math/angles.h>
#include <array>

namespace argos {

   class CEx3LoopFunctions;

   /* One beacon, as the robot receives it */
   struct SBeacon {
      Real Distance = 0.0;   /* m */
      CRadians Bearing;      /* relative to the robot's front, counter-clockwise positive */
   };

   /*
    * A controller with a beacon receiver. Inherit from it next to CCI_Controller:
    *    class ControllerBug1 : public CCI_Controller, public CBeaconsEquipped
    * The referee finds the receiver through it, and writes it every step.
    */
   class CBeaconsEquipped {

   public:

      virtual ~CBeaconsEquipped() = default;

      /* The two beacons, as received just before this ControlStep() */
      const std::array<SBeacon, 2>& Beacons() const { return m_arrBeacons; }

   private:

      friend class CEx3LoopFunctions;

      std::array<SBeacon, 2> m_arrBeacons;
   };
}

#endif
