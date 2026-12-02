/*
 * Exercise 3 - the rules every arena must follow (see "Legal arenas" in the README).
 * Don't modify this file: the tests use their own copy.
 */
#ifndef EX3_ARENA_RULES_HPP
#define EX3_ARENA_RULES_HPP

#include "arena_map.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace argos {

   struct SArenaRules {
      static constexpr Real HALF_EXTENT = 1.6;   /* the free area stays inside [-1.6, 1.6] x [-1.6, 1.6] */
      static constexpr Real MIN_SIDE = 0.6;      /* the free area is at least 60 cm wide and high */
      static constexpr Real MIN_GAP = 0.30;      /* two obstacles touch, or are at least 30 cm apart */
      static constexpr Real MIN_THICKNESS = 0.02;/* a box is at least 2 cm thick */
      static constexpr Real CLEARANCE = 0.15;    /* start, goal and key are at least 15 cm from every obstacle */
      static constexpr Real MIN_START_GOAL = 0.30;  /* start, goal and key are at least 30 cm from each other */
      static constexpr int MAX_BOXES = 40;
      static constexpr Real WALL = 0.02;         /* thickness of the walls around the free area */
   };

   /* Distance between two axis-aligned boxes (0 if they touch or overlap) */
   inline Real BoxDistance(const SBox& a, const SBox& b) {
      Real fDx = std::max<Real>(0.0, std::fabs(a.Centre.GetX() - b.Centre.GetX()) - (a.Width + b.Width) / 2);
      Real fDy = std::max<Real>(0.0, std::fabs(a.Centre.GetY() - b.Centre.GetY()) - (a.Height + b.Height) / 2);
      return std::hypot(fDx, fDy);
   }

   /* Distance from a point to a box (0 inside it) */
   inline Real PointBoxDistance(const CVector2& p, const SBox& b) {
      Real fDx = std::max<Real>(0.0, std::fabs(p.GetX() - b.Centre.GetX()) - b.Width / 2);
      Real fDy = std::max<Real>(0.0, std::fabs(p.GetY() - b.Centre.GetY()) - b.Height / 2);
      return std::hypot(fDx, fDy);
   }

   /* Is p inside (or on the border of) box b? */
   inline bool Covers(const SBox& b, const CVector2& p) {
      const Real EPS = 1e-9;
      return std::fabs(p.GetX() - b.Centre.GetX()) <= b.Width / 2 + EPS &&
             std::fabs(p.GetY() - b.Centre.GetY()) <= b.Height / 2 + EPS;
   }

   /*
    * Is the space between boxes a and b filled by other boxes? (Then it is no gap: for
    * example a door that is shorter than its doorway, with walls on both sides of it.)
    * Checked along the shortest segment between a and b.
    */
   inline bool GapFilled(const SBox& a, const SBox& b, const std::vector<SBox>& vec_all) {
      auto Closest = [](Real f_ca, Real f_ha, Real f_cb, Real f_hb, Real& f_pa, Real& f_pb) {
         Real fLo = std::max(f_ca - f_ha, f_cb - f_hb), fHi = std::min(f_ca + f_ha, f_cb + f_hb);
         if (fLo <= fHi) { f_pa = f_pb = (fLo + fHi) / 2; }              /* the intervals overlap */
         else if (f_ca < f_cb) { f_pa = f_ca + f_ha; f_pb = f_cb - f_hb; }
         else { f_pa = f_ca - f_ha; f_pb = f_cb + f_hb; }
      };
      Real fAx, fBx, fAy, fBy;
      Closest(a.Centre.GetX(), a.Width / 2, b.Centre.GetX(), b.Width / 2, fAx, fBx);
      Closest(a.Centre.GetY(), a.Height / 2, b.Centre.GetY(), b.Height / 2, fAy, fBy);
      CVector2 cA(fAx, fAy), cB(fBx, fBy);
      for (int k = 1; k < 20; ++k) {
         CVector2 p = cA + (cB - cA) * (k / 20.0);
         bool bIn = false;
         for (const SBox& c : vec_all) if (Covers(c, p)) { bIn = true; break; }
         if (!bIn) return false;
      }
      return true;
   }

   /* The four walls around the free area */
   inline std::vector<SBox> ArenaWalls(const SArenaMap& s_map) {
      const Real T = SArenaRules::WALL;
      Real fX0 = s_map.Corner.GetX(), fY0 = s_map.Corner.GetY();
      Real fX1 = fX0 + s_map.Width, fY1 = fY0 + s_map.Height;
      Real fCx = (fX0 + fX1) / 2, fCy = (fY0 + fY1) / 2;
      return {
         {CVector2(fCx, fY0 - T / 2), s_map.Width + 2 * T, T},
         {CVector2(fCx, fY1 + T / 2), s_map.Width + 2 * T, T},
         {CVector2(fX0 - T / 2, fCy), T, s_map.Height},
         {CVector2(fX1 + T / 2, fCy), T, s_map.Height},
      };
   }

   inline std::string Cm(Real f_meters) {
      std::ostringstream s;
      s << std::fixed << std::setprecision(1) << 100 * f_meters << " cm";
      return s.str();
   }

   inline std::string Name(size_t i, size_t un_boxes) {
      static const char* WALLS[4] = { "the bottom wall", "the top wall", "the left wall", "the right wall" };
      return i < un_boxes ? "box " + std::to_string(i + 1) : WALLS[i - un_boxes];
   }

   /* Every rule the arena breaks; empty if it is legal */
   inline std::vector<std::string> CheckArena(const SArenaMap& s_map) {
      using R = SArenaRules;
      std::vector<std::string> vecWhy;
      for (const std::string& s : s_map.Errors) vecWhy.push_back("cannot read " + s);
      if (!s_map.HasArena) { vecWhy.push_back("no arena line"); return vecWhy; }
      if (s_map.Starts != 1) vecWhy.push_back("needs exactly one start line");
      if (s_map.Goals != 1) vecWhy.push_back("needs exactly one goal line");
      if (s_map.Keys != 1) vecWhy.push_back("needs exactly one key line");
      if (s_map.Doors > 1) vecWhy.push_back("at most one door line");
      Real fX0 = s_map.Corner.GetX(), fY0 = s_map.Corner.GetY();
      Real fX1 = fX0 + s_map.Width, fY1 = fY0 + s_map.Height;
      const Real EPS = 1e-6;
      if (s_map.Width < R::MIN_SIDE || s_map.Height < R::MIN_SIDE)
         vecWhy.push_back("the arena must be at least " + Cm(R::MIN_SIDE) + " wide and high");
      if (fX0 < -R::HALF_EXTENT - EPS || fY0 < -R::HALF_EXTENT - EPS || fX1 > R::HALF_EXTENT + EPS || fY1 > R::HALF_EXTENT + EPS)
         vecWhy.push_back("the arena must stay inside x, y in [-1.6, 1.6]");
      if (static_cast<int>(s_map.Boxes.size()) > R::MAX_BOXES)
         vecWhy.push_back("at most " + std::to_string(R::MAX_BOXES) + " boxes");
      if (!vecWhy.empty()) return vecWhy;

      /* the boxes, and the door as one more box */
      std::vector<SBox> vecBoxes = s_map.Boxes;
      if (s_map.Doors == 1) vecBoxes.push_back(s_map.Door);
      size_t unBoxes = vecBoxes.size();
      auto Label = [&](size_t i, size_t un_boxes) {
         if (s_map.Doors == 1 && i == un_boxes - 1) return std::string("the door");
         return Name(i, un_boxes);
      };
      for (size_t i = 0; i < unBoxes; ++i) {
         const SBox& b = vecBoxes[i];
         if (std::min(b.Width, b.Height) < R::MIN_THICKNESS - EPS)
            vecWhy.push_back(Label(i, unBoxes) + " is thinner than " + Cm(R::MIN_THICKNESS));
         if (b.Centre.GetX() - b.Width / 2 < fX0 - EPS || b.Centre.GetX() + b.Width / 2 > fX1 + EPS ||
             b.Centre.GetY() - b.Height / 2 < fY0 - EPS || b.Centre.GetY() + b.Height / 2 > fY1 + EPS)
            vecWhy.push_back(Label(i, unBoxes) + " sticks out of the arena");
      }

      /* the gaps: between any two obstacles (boxes and walls), 0 or at least MIN_GAP */
      std::vector<SBox> vecAll = vecBoxes;
      for (const SBox& w : ArenaWalls(s_map)) vecAll.push_back(w);
      for (size_t i = 0; i < vecAll.size(); ++i) {
         for (size_t j = i + 1; j < vecAll.size(); ++j) {
            if (i >= unBoxes && j >= unBoxes) continue;     /* two walls */
            Real fD = BoxDistance(vecAll[i], vecAll[j]);
            if (fD > EPS && fD < R::MIN_GAP - EPS && !GapFilled(vecAll[i], vecAll[j], vecAll))
               vecWhy.push_back("the gap between " + Label(i, unBoxes) + " and " + Label(j, unBoxes) +
                                " is " + Cm(fD) + ": make them touch, or at least " + Cm(R::MIN_GAP) + " apart");
         }
      }
      /* (with the door open nothing new can be too narrow: the boxes on either side of the
         doorway were already checked against each other above) */

      /* start and goal: inside, clear of every obstacle, not too close to each other */
      auto Clear = [&](const CVector2& p, const std::string& str_what) {
         if (p.GetX() < fX0 || p.GetX() > fX1 || p.GetY() < fY0 || p.GetY() > fY1) {
            vecWhy.push_back("the " + str_what + " is outside the arena");
            return;
         }
         for (size_t i = 0; i < vecAll.size(); ++i) {
            Real fD = PointBoxDistance(p, vecAll[i]);
            if (fD < R::CLEARANCE - EPS) {
               vecWhy.push_back("the " + str_what + " is " + Cm(fD) + " from " + Label(i, unBoxes) +
                                " (at least " + Cm(R::CLEARANCE) + ")");
               return;
            }
         }
      };
      if (s_map.Starts == 1) Clear(s_map.Start, "start");
      if (s_map.Goals == 1) Clear(s_map.Goal, "goal");
      if (s_map.Keys == 1) Clear(s_map.Key, "key");
      auto Apart = [&](int n_a, const CVector2& a, const std::string& str_a, int n_b, const CVector2& b, const std::string& str_b) {
         if (n_a == 1 && n_b == 1 && (a - b).Length() < R::MIN_START_GOAL - EPS)
            vecWhy.push_back("the " + str_a + " and the " + str_b + " must be at least " + Cm(R::MIN_START_GOAL) + " apart");
      };
      Apart(s_map.Starts, s_map.Start, "start", s_map.Goals, s_map.Goal, "goal");
      Apart(s_map.Starts, s_map.Start, "start", s_map.Keys, s_map.Key, "key");
      Apart(s_map.Goals, s_map.Goal, "goal", s_map.Keys, s_map.Key, "key");
      return vecWhy;
   }
}

#endif
