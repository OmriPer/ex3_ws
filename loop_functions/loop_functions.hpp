/*
 * Exercise 3 - the referee. Don't modify.
 *
 *   <loop_functions library="build/lib/libex3_loop_functions" label="ex3_loop_functions"
 *                   map="arenas/room1.map" result="build/check/room1.txt" beacon_order="random" />
 *   beacon_order: key_first (beacon 0 is the key), goal_first, or random (from random_seed)
 *
 * - checks that the arena follows the rules (arena_rules.hpp); an illegal arena ends the run at once
 * - builds the arena from the .map file: the walls around it, the boxes and the door
 * - puts the robot at the start
 * - before every control step, writes the two beacons (the goal and the key, in an order
 *   chosen at random for the run) into the robot's receiver (sensors/beacons.hpp)
 * - the robot USES THE KEY when its centre stays within 5 cm of the key, slower than 1 cm/s,
 *   for 2 seconds in a row: the door disappears
 * - the robot ESCAPES when it does the same at the goal; that ends the run
 * - the robot FAILS when the run ends without that (the time in the .argos file is up),
 *   or when it moves less than 2 cm in a whole minute (stuck)
 * - prints the result, and writes it to the result file if there is one
 */
#ifndef EX3_LOOP_FUNCTIONS_HPP
#define EX3_LOOP_FUNCTIONS_HPP

#include <argos3/core/simulator/loop_functions.h>
#include <argos3/core/utility/datatypes/color.h>
#include <argos3/core/utility/math/vector3.h>
#include "arena_rules.hpp"
#include <string>
#include <vector>

namespace argos {

   class CPiPuckEntity;
   class CBoxEntity;
   class CBeaconsEquipped;

   class CEx3LoopFunctions : public CLoopFunctions {

   public:

      static constexpr Real AT_RADIUS = 0.05;        /* m: at the key / at the goal */
      static constexpr Real STILL_SPEED = 0.01;      /* m/s */
      static constexpr Real STILL_TIME = 2.0;        /* s */
      static constexpr Real STUCK_TIME = 60.0;       /* s */
      static constexpr Real STUCK_DISTANCE = 0.02;   /* m */

      void Init(TConfigurationNode& t_tree) override;
      void Reset() override;
      void PreStep() override;
      void PostStep() override;
      bool IsExperimentFinished() override;
      void PostExperiment() override;

      /* for the drawing */
      const SArenaMap& Map() const { return m_sMap; }
      bool Legal() const { return m_vecIllegal.empty(); }
      bool Escaped() const { return m_bEscaped; }
      bool KeyUsed() const { return m_bKeyUsed; }
      const std::vector<CVector3>& Trail() const { return m_vecTrail; }
      const std::vector<CColor>& TrailColors() const { return m_vecTrailColor; }

   private:

      CVector2 RobotPosition() const;
      void WriteBeacons();

      SArenaMap m_sMap;
      std::vector<std::string> m_vecIllegal;
      std::string m_strMap, m_strResult;
      CPiPuckEntity* m_pcRobot = nullptr;
      CBeaconsEquipped* m_pcReceiver = nullptr;
      CBoxEntity* m_pcDoor = nullptr;
      bool m_bKeyFirst = false;      /* is the key beacon 0? */
      UInt32 m_unSteps = 0;
      Real m_fDriven = 0.0;
      UInt32 m_unTouches = 0;
      bool m_bTouching = false;
      UInt32 m_unStillAtKey = 0, m_unStillAtGoal = 0;
      bool m_bKeyUsed = false, m_bEscaped = false, m_bStuck = false;
      Real m_fKeyTime = -1.0;
      CVector2 m_cLast, m_cCheckpoint;
      std::vector<CVector3> m_vecTrail;
      std::vector<CColor> m_vecTrailColor;
   };
}

#endif
