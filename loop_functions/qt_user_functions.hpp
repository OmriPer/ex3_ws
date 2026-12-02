/*
 * Exercise 3 - what the ARGoS window draws. Don't modify.
 *   - the two beacons, the same for the key and the goal: a ring of 5 cm (where standing counts).
 *     The key's ring fills when the key is used, the goal's when the robot escapes.
 *   - the robot's trail, in the color of its LEDs at each moment
 */
#ifndef EX3_QT_USER_FUNCTIONS_HPP
#define EX3_QT_USER_FUNCTIONS_HPP

#include <argos3/plugins/simulator/visualizations/qt-opengl/qtopengl_user_functions.h>

namespace argos {

   class CEx3LoopFunctions;

   class CEx3QTUserFunctions : public CQTOpenGLUserFunctions {

   public:

      CEx3QTUserFunctions();

      void DrawInWorld() override;

   private:

      CEx3LoopFunctions& m_cLoopFunctions;
   };
}

#endif
