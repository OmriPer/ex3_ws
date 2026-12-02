/*
 * Exercise 3 - what the ARGoS window draws. Don't modify. See qt_user_functions.hpp.
 */
#include "qt_user_functions.hpp"
#include "loop_functions.hpp"
#include <argos3/core/simulator/simulator.h>
#include <argos3/core/utility/math/ray3.h>

namespace argos {

   CEx3QTUserFunctions::CEx3QTUserFunctions() :
      m_cLoopFunctions(dynamic_cast<CEx3LoopFunctions&>(CSimulator::GetInstance().GetLoopFunctions())) {}

   void CEx3QTUserFunctions::DrawInWorld() {
      if (!m_cLoopFunctions.Legal()) return;
      const SArenaMap& sMap = m_cLoopFunctions.Map();
      auto Ring = [&](const CVector2& c, bool b_filled) {
         CVector3 cAt(c.GetX(), c.GetY(), 0.003);
         DrawCircle(cAt, CQuaternion(), CEx3LoopFunctions::AT_RADIUS, CColor::CYAN, b_filled);
         DrawCircle(cAt, CQuaternion(), 0.015, CColor::CYAN, true);
      };
      Ring(sMap.Key, m_cLoopFunctions.KeyUsed());
      Ring(sMap.Goal, m_cLoopFunctions.Escaped());
      const std::vector<CVector3>& vecTrail = m_cLoopFunctions.Trail();
      const std::vector<CColor>& vecColor = m_cLoopFunctions.TrailColors();
      for (size_t i = 1; i < vecTrail.size(); ++i) {
         DrawRay(CRay3(vecTrail[i - 1], vecTrail[i]), vecColor[i], 3.0);
      }
   }

   REGISTER_QTOPENGL_USER_FUNCTIONS(CEx3QTUserFunctions, "ex3_qt_user_functions")
}
