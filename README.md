## About The Project

This project provides an analytical tool for estimating the active flight time (burn time) of multistage launch vehicles required to reach a target orbit.

Traditionally, determining the exact engine cutoff time requires solving complex boundary value problems and numerically integrating the equations of motion with an optimized pitch program (e.g., Bilinear Tangent law).

This tool bypasses the need for full trajectory integration by using a **semi-empirical phase-velocity model**. It evaluates the total energy requirements of the target orbit and dynamically calculates gravity and aerodynamic drag losses as a function of the vehicle's accumulated velocity. This approach provides a fast, physics-grounded engineering estimate of the energy-equivalent time ($t_\Sigma$).

**Key Use Cases:**
* Rapid preliminary energetic analysis of launch vehicle architectures.
* Establishing an accurate upper integration limit ($t_f$) for further complex ballistic simulations.
* Evaluating the impact of dynamic losses (gravity and drag) on multi-stage rockets without configuring a 3DOF/6DOF simulator.

*(Note: A full academic paper detailing the mathematical apparatus of this phase-velocity model is currently pending publication. A link will be added here once available.)*

## Installation

This project uses [uv](https://docs.astral.sh/uv/) for dependency management.

**Install uv:**
```bash
# macOS/Linux
curl -LsSf https://astral.sh/uv/install.sh | sh

# Windows
powershell -c "irm https://astral.sh/uv/install.ps1 | iex"
```

**Clone the repository:**
```bash
git clone <repository-url>
cd launch-vehicle-energetics
```

Dependencies are automatically managed through the inline script metadata (PEP 723).

## Usage

Run the analysis by specifying a launch vehicle configuration and target orbit altitude:

```bash
uv run main.py <vehicle_name> <altitude_km>
```

**Example:**
```bash
uv run main.py f9 400
```

This command analyzes the Falcon 9 launch vehicle for a 400 km orbit.

**Available launch vehicles:**
- `f9` - Falcon 9
- `a62` - Ariane 62
- `h3` - JAXA H3

**Output includes:**
- Orbital velocity requirements (kinetic energy)
- Altitude penalty (potential energy)
- Total characteristic velocity (Δv)
- Ideal burn time (vacuum, no gravity)
- Real burn time (with gravity & drag losses)
- Stage-by-stage breakdown