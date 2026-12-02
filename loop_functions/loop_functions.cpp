/*
 * Exercise 3 - the referee. Don't modify. See loop_functions.hpp.
 */
#include "loop_functions.hpp"
#include "../sensors/beacons.hpp"
#include <argos3/core/simulator/simulator.h>
#include <argos3/core/simulator/physics_engine/physics_engine.h>
#include <argos3/core/utility/logging/argos_log.h>
#include <argos3/core/utility/math/rng.h>
#include <argos3/plugins/simulator/entities/box_entity.h>
#include <argos3/plugins/simulator/entities/led_equipped_entity.h>
#include <argos3/plugins/robots/pi-puck/simulator/pipuck_entity.h>
#include <fstream>
#include <iomanip>

namespace argos {

   /* Height of the boxes and walls, in meters */
   static const Real BOX_HEIGHT = 0.08;
   /* A new trail point after the robot moved this far, in meters */
   static const Real TRAIL_STEP = 0.01;

   /****************************************/
   /****************************************/

   void CEx3LoopFunctions::Init(TConfigurationNode& t_tree) {
      GetNodeAttribute(t_tree, "map", m_strMap);
      GetNodeAttributeOrDefault(t_tree, "result", m_strResult, m_strResult);
      m_sMap = ReadArenaMap(m_strMap);
      m_vecIllegal = CheckArena(m_sMap);

      CSpace::TMapPerType& tRobots = GetSpace().GetEntitiesByType("pipuck");
      if (tRobots.size() != 1) THROW_ARGOSEXCEPTION("Exercise 3 needs exactly one Pi-puck in the .argos file");
      m_pcRobot = any_cast<CPiPuckEntity*>(tRobots.begin()->second);
      m_pcReceiver = dynamic_cast<CBeaconsEquipped*>(&m_pcRobot->GetControllableEntity().GetController());
      if (m_pcReceiver == nullptr)
         THROW_ARGOSEXCEPTION("Exercise 3 referee: the controller must inherit from CBeaconsEquipped (sensors/beacons.hpp)");

      if (!m_vecIllegal.empty()) {
         LOGERR << "[ex3] " << m_strMap << " is not a legal arena:" << std::endl;
         for (const std::string& s : m_vecIllegal) LOGERR << "[ex3]   - " << s << std::endl;
         return;
      }

      /* which beacon is which: beacon_order="key_first" or "goal_first", or random (from the
         random_seed in the .argos file) */
      std::string strOrder = "random";
      GetNodeAttributeOrDefault(t_tree, "beacon_order", strOrder, strOrder);
      if (strOrder == "key_first") m_bKeyFirst = true;
      else if (strOrder == "goal_first") m_bKeyFirst = false;
      else if (strOrder == "random") m_bKeyFirst = CRandom::CreateRNG("argos")->Bernoulli(0.5);
      else THROW_ARGOSEXCEPTION("beacon_order must be key_first, goal_first or random");

      /* the robot first, so that no box is added on top of it */
      if (!m_pcRobot->GetEmbodiedEntity().MoveTo(
             CVector3(m_sMap.Start.GetX(), m_sMap.Start.GetY(), 0.0),
             CQuaternion(ToRadians(CDegrees(m_sMap.StartHeading)), CVector3::Z))) {
         THROW_ARGOSEXCEPTION("cannot put the robot at the start of " << m_strMap);
      }

      /* the walls, the boxes and the door */
      int nBox = 0;
      auto AddBox = [&](const SBox& s_box, const std::string& str_id) {
         CBoxEntity* pcBox = new CBoxEntity(str_id.empty() ? "box" + std::to_string(nBox++) : str_id,
                                            CVector3(s_box.Centre.GetX(), s_box.Centre.GetY(), 0.0),
                                            CQuaternion(), false,
                                            CVector3(s_box.Width, s_box.Height, BOX_HEIGHT));
         AddEntity(*pcBox);
         return pcBox;
      };
      for (const SBox& s : ArenaWalls(m_sMap)) AddBox(s, "");
      for (const SBox& s : m_sMap.Boxes) AddBox(s, "");
      if (m_sMap.Doors == 1 && !m_sMap.DoorOpen) m_pcDoor = AddBox(m_sMap.Door, "door");

      m_cLast = m_cCheckpoint = m_sMap.Start;
      WriteBeacons();
   }

   /****************************************/
   /****************************************/

   /* The Reset button of the ARGoS window: the same run again, from the start */
   void CEx3LoopFunctions::Reset() {
      if (!Legal()) return;
      m_pcRobot->GetEmbodiedEntity().MoveTo(
         CVector3(m_sMap.Start.GetX(), m_sMap.Start.GetY(), 0.0),
         CQuaternion(ToRadians(CDegrees(m_sMap.StartHeading)), CVector3::Z));
      if (m_sMap.Doors == 1 && !m_sMap.DoorOpen && m_pcDoor == nullptr) {
         m_pcDoor = new CBoxEntity("door", CVector3(m_sMap.Door.Centre.GetX(), m_sMap.Door.Centre.GetY(), 0.0),
                                   CQuaternion(), false, CVector3(m_sMap.Door.Width, m_sMap.Door.Height, BOX_HEIGHT));
         AddEntity(*m_pcDoor);
      }
      m_unSteps = 0; m_fDriven = 0.0; m_unTouches = 0; m_bTouching = false;
      m_unStillAtKey = m_unStillAtGoal = 0;
      m_bKeyUsed = m_bEscaped = m_bStuck = false; m_fKeyTime = -1.0;
      m_cLast = m_cCheckpoint = m_sMap.Start;
      m_vecTrail.clear(); m_vecTrailColor.clear();
      WriteBeacons();
   }

   /****************************************/
   /****************************************/

   CVector2 CEx3LoopFunctions::RobotPosition() const {
      const CVector3& c = m_pcRobot->GetEmbodiedEntity().GetOriginAnchor().Position;
      return CVector2(c.GetX(), c.GetY());
   }

   /* The two beacons, as the robot receives them now */
   void CEx3LoopFunctions::WriteBeacons() {
      CVector2 cPos = RobotPosition();
      CRadians cZ, cY, cX;
      m_pcRobot->GetEmbodiedEntity().GetOriginAnchor().Orientation.ToEulerAngles(cZ, cY, cX);
      auto Read = [&](const CVector2& c_beacon) {
         SBeacon s;
         CVector2 cTo = c_beacon - cPos;
         s.Distance = cTo.Length();
         s.Bearing = s.Distance > 1e-9 ? (cTo.Angle() - cZ).SignedNormalize() : CRadians::ZERO;
         return s;
      };
      m_pcReceiver->m_arrBeacons[m_bKeyFirst ? 0 : 1] = Read(m_sMap.Key);
      m_pcReceiver->m_arrBeacons[m_bKeyFirst ? 1 : 0] = Read(m_sMap.Goal);
   }

   /****************************************/
   /****************************************/

   void CEx3LoopFunctions::PreStep() {
      if (Legal()) WriteBeacons();
   }

   /****************************************/
   /****************************************/

   void CEx3LoopFunctions::PostStep() {
      if (!Legal() || m_bEscaped) return;
      ++m_unSteps;
      const Real fDt = CPhysicsEngine::GetSimulationClockTick();
      CVector2 cPos = RobotPosition();

      /* distance driven, touches */
      Real fStep = (cPos - m_cLast).Length();
      m_fDriven += fStep;
      m_cLast = cPos;
      bool bTouching = m_pcRobot->GetEmbodiedEntity().IsCollidingWithSomething();
      if (bTouching && !m_bTouching) ++m_unTouches;
      m_bTouching = bTouching;

      /* at the key / at the goal: close and still, for STILL_TIME in a row */
      bool bStill = fStep < STILL_SPEED * fDt;
      UInt32 unNeeded = static_cast<UInt32>(STILL_TIME / fDt + 0.5);
      m_unStillAtKey = ((cPos - m_sMap.Key).Length() < AT_RADIUS && bStill) ? m_unStillAtKey + 1 : 0;
      m_unStillAtGoal = ((cPos - m_sMap.Goal).Length() < AT_RADIUS && bStill) ? m_unStillAtGoal + 1 : 0;
      if (!m_bKeyUsed && m_unStillAtKey >= unNeeded) {
         m_bKeyUsed = true;
         m_fKeyTime = m_unSteps * fDt;
         if (m_pcDoor != nullptr) { RemoveEntity(*m_pcDoor); m_pcDoor = nullptr; }
         LOG << "[ex3] the key was used at " << m_fKeyTime << " s" << std::endl;
      }
      if (m_unStillAtGoal >= unNeeded) m_bEscaped = true;

      /* stuck: moved less than STUCK_DISTANCE in the last STUCK_TIME */
      UInt32 unWindow = static_cast<UInt32>(STUCK_TIME / fDt + 0.5);
      if (m_unSteps % unWindow == 0) {
         if (!m_bEscaped && (cPos - m_cCheckpoint).Length() < STUCK_DISTANCE) m_bStuck = true;
         m_cCheckpoint = cPos;
      }

      /* the trail, in the color of the robot's LEDs */
      CColor cColor = m_pcRobot->GetLEDEquippedEntity().GetLED(0).GetColor();
      CVector3 cPos3(cPos.GetX(), cPos.GetY(), 0.005);
      if (m_vecTrail.empty() || (cPos3 - m_vecTrail.back()).Length() > TRAIL_STEP || cColor != m_vecTrailColor.back()) {
         m_vecTrail.push_back(cPos3);
         m_vecTrailColor.push_back(cColor);
      }
   }

   /****************************************/
   /****************************************/

   bool CEx3LoopFunctions::IsExperimentFinished() {
      return !Legal() || m_bEscaped || m_bStuck;
   }

   /****************************************/
   /****************************************/

   void CEx3LoopFunctions::PostExperiment() {
      const Real fDt = CPhysicsEngine::GetSimulationClockTick();
      std::ostringstream cLine;
      cLine << std::fixed << std::setprecision(2);
      if (!Legal()) {
         cLine << "result=illegal";
         for (const std::string& s : m_vecIllegal) cLine << " | " << s;
      } else {
         cLine << "result=" << (m_bEscaped ? "escaped" : "failed")
               << " time=" << m_unSteps * fDt
               << " driven=" << m_fDriven
               << " key=" << (m_bKeyUsed ? "used" : "unused")
               << " touches=" << m_unTouches;
         if (!m_bEscaped) cLine << " why=" << (m_bStuck ? "stuck" : "time_up");
      }
      LOG << "[ex3] " << m_strMap << " " << m_pcRobot->GetId() << ": " << cLine.str() << std::endl;
      if (!m_strResult.empty()) {
         std::ofstream cFile(m_strResult);
         cFile << cLine.str() << std::endl;
      }
   }

   /****************************************/
   /****************************************/

   REGISTER_LOOP_FUNCTIONS(CEx3LoopFunctions, "ex3_loop_functions");
}
