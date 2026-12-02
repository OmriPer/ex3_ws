/*
 * Exercise 3 - the arena files (arenas/*.map).
 * Don't modify this file.
 *
 * A .map file, one item per line, everything in meters, '#' starts a comment:
 *
 *   arena  x0 y0 width height    the free area: (x0, y0) is its lower-left corner.
 *                                Walls are added around it.
 *   start  x y [heading]         where the robot starts, and which way it faces:
 *                                degrees, counter-clockwise from +x (default 0)
 *   goal   x y                   where the robot must go
 *   box    cx cy width height    an obstacle: its centre and its size
 *
 *   key    x y                   standing on the key opens the door
 *   door   cx cy width height [open]   a box that disappears when the key is used.
 *                                "open" at the end: there is no door from the start
 *
 * Only the simulator reads these files: your robot knows nothing of them.
 */
#ifndef EX3_ARENA_MAP_HPP
#define EX3_ARENA_MAP_HPP

#include <argos3/core/utility/math/vector2.h>
#include <argos3/core/utility/configuration/argos_exception.h>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace argos {

   /* An axis-aligned box: centre and size */
   struct SBox {
      CVector2 Centre;
      Real Width = 0, Height = 0;
   };

   struct SArenaMap {
      bool HasArena = false;
      CVector2 Corner;              /* lower-left corner of the free area */
      Real Width = 0, Height = 0;
      int Starts = 0, Goals = 0, Keys = 0, Doors = 0;   /* how many of each line */
      CVector2 Start, Goal, Key;
      SBox Door;
      bool DoorOpen = false;        /* "open" at the end of the door line */
      Real StartHeading = 0;        /* degrees */
      std::vector<SBox> Boxes;
      std::vector<std::string> Errors;   /* lines that could not be read */
   };

   inline SArenaMap ReadArenaMap(const std::string& str_map) {
      std::ifstream cFile(str_map);
      if (!cFile) THROW_ARGOSEXCEPTION("cannot open the arena file \"" << str_map << "\"");
      SArenaMap sMap;
      std::string strLine;
      int nLine = 0;
      while (std::getline(cFile, strLine)) {
         ++nLine;
         std::istringstream cLine(strLine.substr(0, strLine.find('#')));
         std::string strKey;
         if (!(cLine >> strKey)) continue;
         Real a[4];
         bool bOk = true;
         if (strKey == "arena") {
            bOk = static_cast<bool>(cLine >> a[0] >> a[1] >> a[2] >> a[3]);
            if (bOk) { sMap.HasArena = true; sMap.Corner.Set(a[0], a[1]); sMap.Width = a[2]; sMap.Height = a[3]; }
         } else if (strKey == "start") {
            bOk = static_cast<bool>(cLine >> a[0] >> a[1]);
            if (bOk) {
               ++sMap.Starts; sMap.Start.Set(a[0], a[1]);
               if (!(cLine >> sMap.StartHeading)) sMap.StartHeading = 0;
            }
         } else if (strKey == "goal") {
            bOk = static_cast<bool>(cLine >> a[0] >> a[1]);
            if (bOk) { ++sMap.Goals; sMap.Goal.Set(a[0], a[1]); }
         } else if (strKey == "key") {
            bOk = static_cast<bool>(cLine >> a[0] >> a[1]);
            if (bOk) { ++sMap.Keys; sMap.Key.Set(a[0], a[1]); }
         } else if (strKey == "door") {
            bOk = static_cast<bool>(cLine >> a[0] >> a[1] >> a[2] >> a[3]);
            if (bOk) {
               ++sMap.Doors; sMap.Door = {CVector2(a[0], a[1]), a[2], a[3]};
               std::string strOpen;
               if (cLine >> strOpen) { bOk = strOpen == "open"; sMap.DoorOpen = bOk; }
            }
         } else if (strKey == "box") {
            bOk = static_cast<bool>(cLine >> a[0] >> a[1] >> a[2] >> a[3]);
            if (bOk) sMap.Boxes.push_back({CVector2(a[0], a[1]), a[2], a[3]});
         } else {
            bOk = false;
         }
         if (!bOk) sMap.Errors.push_back("line " + std::to_string(nLine) + ": \"" + strLine + "\"");
      }
      return sMap;
   }
}

#endif
