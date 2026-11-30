# foerster2015crazyflie — System identification of the Crazyflie 2.0 nano quadrocopter

J. Förster, Bachelor thesis, ETH Zurich, 2015, doi:10.3929/ethz-b-000214143. PDF: `../foerster2015crazyflie.pdf` (retrieved from the ETH Research Collection). Written 2026-11-30 from the PDF.

**Role in the thesis:** source of the inertia matrix used by the common controller (Ch4, Table of controller parameters; V10 closed in round 6).

## Contents (from the abstract and table of contents)
1. **Inertia (Ch. 2):** pendulum (swing) experiments; moment of inertia from the oscillation period; linear and nonlinear fits; verification experiment.
2. **Motor parameters (Ch. 3):** mappings between motor command, thrust, torque and rotor angular velocity from a force/torque sensor and a laser tachometer; a motor transfer function from sinusoidal inputs.
3. **Drag coefficients (Ch. 4):** air blown onto the vehicle mounted on the force/torque sensor.

## Values used in the thesis
- Eq. (2.18), inertia I_CF,2: diagonal 16.571710, 16.655602, 29.261652 × 10⁻⁶ kg m²; off-diagonal entries 0.72–1.80 × 10⁻⁶ kg m² (neglected by the controller).
- Vehicle mass m_CF = 28.0 g, measured with scales.

## Careful with
- The identified vehicle is the 28 g Crazyflie 2.0, not the heavier vehicles flown in this thesis; the thesis states this as a known approximation (Ch4).
- The friction coefficients of the swing experiment were an order of magnitude larger than predicted; the author left this uninvestigated (§2.5). The inertia values themselves passed the verification of §2.6.
