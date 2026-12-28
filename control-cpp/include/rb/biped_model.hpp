// Written by models/make_biped.py. Nominal data; the simulated robot differs a little.
#pragma once

namespace rb::biped {
constexpr double kHip = 0.09, kThigh = 0.34, kShank = 0.34, kAnkle = 0.06;  // m
constexpr double kFootLength = 0.11, kFootWidth = 0.05, kFootForward = 0.015;  // half sizes and offset, m
constexpr double kTrunk = 14.0, kTrunkCom = 0.2, kThighMass = 3.2, kShankMass = 2.4, kFootMass = 0.9;
constexpr double kStand[5] = {0.0, -0.225, 0.45, -0.225, 0.0};
constexpr double kLimit[5] = {90.0, 110.0, 120.0, 70.0, 40.0};  // N m
}  // namespace rb::biped
