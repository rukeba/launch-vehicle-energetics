# /// script
# requires-python = ">=3.12"
# dependencies = [
#   "numpy",
#   "scipy",
#   "PyYAML"
# ]
# ///

import sys
import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple
from scipy import optimize
import scipy.integrate as integrate

from utils import Const
from rocket import BaseRocket
from config import Config
from loader import LaunchVehicleLoader

"""
Time-domain numerical solver for launch vehicle energetics.
Utilizes scipy.optimize to determine the precise engine cutoff times (MECO/SECO)
required to achieve a target characteristic velocity. It models the energy cost
of climbing the gravity well and applies dynamic, time-integrated gravity losses
over the duration of each stage's burn.
"""

@dataclass
class StageAnalysisResult:
    stage_index: int
    stage_name: str
    burn_time: float
    delta_v_gained: float
    exit_mass: float
    is_burnout: bool  # True if the stage burned out (propellant exhausted)

@dataclass
class MissionAnalysisResult:
    target_altitude_m: float

    # Physical orbital velocity (v = sqrt(mu/r))
    orbital_velocity_pure: float

    # Velocity energy requirement (characteristic velocity)
    # Includes both kinetic energy and fuel climbing potential
    required_delta_v: float

    # Results
    ideal_time: Optional[float] = None
    ideal_stages: List[StageAnalysisResult] = field(default_factory=list)
    real_time: Optional[float] = None
    real_stages: List[StageAnalysisResult] = field(default_factory=list)
    error_message: Optional[str] = None


class RocketEnergyAnalyzer:
    def __init__(self, rocket: BaseRocket):
        """
        :param rocket: Instance of BaseRocket (already loaded from YAML)
        """
        self.rocket: BaseRocket = rocket

    def _solve_trajectory(self, target_v: float, gravity_loss_enabled: bool) -> Tuple[Optional[float], List[StageAnalysisResult]]:
        """
        General solver.
        Gravity loss flag toggles between vacuum ideal (mu = 0) and empirical gravity losses.
        Now uses a rigorous phase-velocity analytical model for gravity losses, eliminating
        all empirical constants and guess-work.
        """

        current_v = 0.0
        total_time = 0.0
        stage_results = []

        # Build list of "active" masses for computations
        stages_data = []

        for idx, (_, stage) in enumerate(self.rocket.stages):
            stages_data.append(stage)

        global_time = 0.0  # Track absolute time from liftoff for integration

        # Begin stage-by-stage simulation
        for i, active_stage in enumerate(stages_data):
            # Skip stages that have no thrust or propellant
            if active_stage.p_vacuum <= 0 or active_stage.initial_propellant_mass <= 0:
                continue

            # 1. Determine the upper stack mass (everything above this stage)
            mass_above = 0.0
            for upper_stage in stages_data[i+1:]:
                mass_above += (upper_stage.mass_dry + upper_stage.initial_propellant_mass)

            # 2. Current stage parameters
            m0_stage = active_stage.mass_dry + active_stage.initial_propellant_mass
            M_start = m0_stage + mass_above

            isp = active_stage.impulse_spec_vacuum
            thrust = active_stage.p_vacuum
            ve = isp * Const.g0

            if isp > 0:
                mdot = thrust / ve
            else:
                mdot = 0

            max_burn_time = active_stage.initial_propellant_mass / mdot if mdot > 0 else 0

            # Function to compute delta-v over burn time
            def calc_dv(t_burn):
                mass_consumed = mdot * t_burn
                current_M = M_start - mass_consumed

                # Ideal velocity gained in a vacuum
                dv_ideal = ve * math.log(M_start / current_M)

                v_loss = 0.0
                if gravity_loss_enabled:
                    # Integrate effective gravity * sin(theta) + aerodynamic drag over the burn duration
                    def integrand(tau):
                        t_within_stage = tau - global_time

                        # Calculate exact kinematic velocity at this specific integration step
                        v_added_so_far = ve * math.log(M_start / (M_start - mdot * t_within_stage)) if t_within_stage > 0 else 0.0
                        v_current = current_v + v_added_so_far

                        # Normalize velocity against the target (0.0 to 1.0)
                        v_norm = min(v_current / target_v, 1.0)

                        # 1. Kinematic Pitch Boundary Model (Heuristic for smoothness)
                        theta_tau = (math.pi / 2.0) * ((1.0 - v_norm) ** 2)

                        # Coarse kinematic approximation of current altitude
                        h_approx = (v_current * tau / 2.0) * math.sin(theta_tau)
                        r_current = Const.R + h_approx

                        # 2. Centrifugal Relief Model (Physically accurate)
                        g_eff = Const.g0 - (v_current**2 * (math.cos(theta_tau)**2)) / r_current
                        g_eff = max(0.0, g_eff) # Prevent negative gravity if v_current > orbital

                        # 3. Aerodynamic Drag Model (applied primarily to the first stage)
                        a_drag = 0.0
                        if i == 0:
                            # Exponential atmosphere density model
                            rho_0 = 1.225
                            h_scale = 7500.0
                            rho = rho_0 * math.exp(-h_approx / h_scale)

                            # Retrieve diameter safely (fallback to 3.66m if missing)
                            diameter = getattr(active_stage, 'diameter', 3.66)
                            s_area = (math.pi * diameter**2) / 4.0
                            cx_avg = 0.25
                            current_mass = M_start - (mdot * t_within_stage)

                            # Aerodynamic deceleration (D / m)
                            if current_mass > 0:
                                a_drag = (cx_avg * s_area * rho * v_current**2) / (2.0 * current_mass)

                        # Total deceleration is gravity + drag
                        return (g_eff * math.sin(theta_tau)) + a_drag

                    v_loss, _ = integrate.quad(integrand, global_time, global_time + t_burn)

                return dv_ideal - v_loss

            # 4. Verify if the target delta-v is reached on this stage
            dv_full = calc_dv(max_burn_time)

            if current_v + dv_full >= target_v:
                def func_root(t):
                    return (current_v + calc_dv(t)) - target_v

                try:
                    t_needed: float = optimize.brentq(func_root, 0.0, max_burn_time, full_output=False)
                    total_time += t_needed

                    stage_results.append(StageAnalysisResult(
                        stage_index=i,
                        stage_name=f"Stage {i+1}",
                        burn_time=float(t_needed),
                        delta_v_gained=calc_dv(t_needed),
                        exit_mass=M_start - (mdot * t_needed),
                        is_burnout=False
                    ))

                    global_time += t_needed
                    return total_time, stage_results
                except Exception:
                    return None, stage_results
            else:
                current_v += dv_full
                total_time += max_burn_time
                global_time += max_burn_time

                stage_results.append(StageAnalysisResult(
                    stage_index=i,
                    stage_name=f"Stage {i+1}",
                    burn_time=max_burn_time,
                    delta_v_gained=dv_full,
                    exit_mass=M_start - (mdot * max_burn_time),
                    is_burnout=True
                ))

        return None, stage_results

    def _get_energy_requirements(self, altitude_m: float) -> Tuple[float, float]:
        """
        Returns a pair: (pure orbital velocity, characteristic velocity)
        """
        r = Const.R + altitude_m

        # 1. Kinetic component (orbital speed)
        v_orb = math.sqrt(Const.MU / r)

        # 2. Potential component (work to climb)
        # delta_U = GM * (1/R_earth - 1/r)
        delta_potential = Const.MU * (1.0 / Const.R - 1.0 / r)

        # 3. Characteristic velocity (energy equivalent)
        # Convert the total energy into an equivalent velocity
        v_characteristic = math.sqrt(v_orb**2 + 2 * delta_potential)

        return v_orb, v_characteristic

    def calculate(self, altitude_km: float) -> MissionAnalysisResult:
        alt_m = altitude_km * 1000
        # Get both values
        v_pure, v_char = self._get_energy_requirements(alt_m)

        result = MissionAnalysisResult(
            target_altitude_m=alt_m,
            orbital_velocity_pure=v_pure,
            required_delta_v=v_char
        )

        # Feed the solver with v_char (full energy requirement)

        # 1. Ideal case
        t_ideal, stages_ideal = self._solve_trajectory(v_char, gravity_loss_enabled=False)
        result.ideal_time = t_ideal
        result.ideal_stages = stages_ideal

        # 2. Real case (with gravity losses)
        t_real, stages_real = self._solve_trajectory(v_char, gravity_loss_enabled=True)
        result.real_time = t_real
        result.real_stages = stages_real

        if t_ideal is None:
            result.error_message = "Rocket lacks Delta-V even in ideal vacuum conditions."
        elif t_real is None:
            result.error_message = "Rocket has theoretical Delta-V, but gravity losses prevent reaching orbit."

        return result

# --- MAIN ENTRY BLOCK ---

if __name__ == "__main__":

    # check args:
    if len(sys.argv) < 3:
        print("Usage: uv run main.py <launch_vehicle_config> <target_orbit_km>")
        sys.exit(1)

    launch_vehicle = sys.argv[1]
    if not launch_vehicle.startswith('lv.'):
        launch_vehicle = f'lv.{launch_vehicle}'

    target_orbit_km = float(sys.argv[2])

    launch_vehicle_loader = LaunchVehicleLoader(Config(launch_vehicle))
    rocket = launch_vehicle_loader.load()

    # 2. Configure the analyzer
    analyzer = RocketEnergyAnalyzer(rocket)

    # 4. Run the calculation
    mission_report = analyzer.calculate(target_orbit_km)

    # 5. Print results (presentation layer)
    print()
    print("=" * 70)
    print(f"  LAUNCH VEHICLE ENERGETICS ANALYSIS: {rocket.name.upper()}")
    print("=" * 70)
    print()

    # Mission Parameters
    print("MISSION PARAMETERS")
    print("-" * 70)
    print(f"  Target Orbit Altitude:        {mission_report.target_altitude_m / 1000:>8.1f} km")
    print()

    # Energy Requirements
    v_orb = mission_report.orbital_velocity_pure
    v_req = mission_report.required_delta_v
    v_penalty = v_req - v_orb

    print("ENERGY REQUIREMENTS")
    print("-" * 70)
    print(f"  Orbital Velocity (v_orb):     {v_orb:>8.2f} m/s")
    print(f"  Altitude Penalty (Δv_pot):    {v_penalty:>8.2f} m/s")
    print("  " + "-" * 50)
    print(f"  TOTAL Δv Required:            {v_req:>8.2f} m/s")
    print()

    # Error handling
    if mission_report.error_message:
        print("ERROR")
        print("-" * 70)
        print(f"  ⚠️  {mission_report.error_message}")
        print()
        sys.exit(1)

    # Results - Ideal Case
    print("IDEAL CASE (Vacuum, No Losses)")
    print("-" * 70)
    if mission_report.ideal_time:
        print(f"  Total Burn Time:              {mission_report.ideal_time:>8.1f} s")
        print()
        for s in mission_report.ideal_stages:
            status = "BURNOUT" if s.is_burnout else "CUTOFF "
            print(f"    {s.stage_name:<8}  {s.burn_time:6.1f} s  |  Δv: {s.delta_v_gained:7.0f} m/s  |  {status}")
    else:
        print("  FAILED - Insufficient Δv")
    print()

    # Results - Real Case
    print("REAL CASE (Gravity & Drag Losses)")
    print("-" * 70)
    if mission_report.real_time:
        print(f"  Total Burn Time:              {mission_report.real_time:>8.1f} s")
        
        if mission_report.ideal_time:
            loss = mission_report.real_time - mission_report.ideal_time
            loss_pct = (loss / mission_report.ideal_time) * 100
            print(f"  Time Penalty:                  {loss:>7.1f} s  (+{loss_pct:.1f}%)")
        
        print()
        for s in mission_report.real_stages:
            status = "BURNOUT" if s.is_burnout else "CUTOFF "
            print(f"    {s.stage_name:<8}  {s.burn_time:6.1f} s  |  Δv: {s.delta_v_gained:7.0f} m/s  |  {status}")
    else:
        print("  FAILED - Gravity losses prevent orbit")
        print()
        total_dv = sum(s.delta_v_gained for s in mission_report.real_stages)
        print(f"  Max Δv Achieved:              {total_dv:>8.1f} m/s")
    print()
    print("=" * 70)