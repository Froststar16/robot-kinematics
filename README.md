# 6-DOF Robotic Kinematics Engine

An industrial-grade kinematics library for 6-axis serial manipulators. Features high-precision Inverse Kinematics (IK) and real-time 3D trajectory visualization.



## 🛠 Features
- **Multi-Robot Support:** Pre-configured DH parameters for industrial robotic arms including **UR5**, **KUKA KR6**, and **ABB IRB 120**.
- **Numerical IK Solver:** Robust Damped Least Squares (DLS) method for handling singular configurations.
- **Trajectory Planning:** Support for linear, circular, and 3D spiral (helical) paths.
- **Safety Constraints:** Integrated joint limit clamping for physical safety.

## 📐 Mathematical Foundation
The project utilizes the **Standard Denavit-Hartenberg (DH)** convention to define link transformations. The Inverse Kinematics are solved iteratively using a **6x6 Numerical Jacobian** with Levenberg-Marquardt damping:
$$\Delta q = J^T (J J^T + \lambda^2 I)^{-1} e$$



## 🚀 Installation & Usage
1. Clone the repository:
   `git clone https://github.com/Froststar16/robot-kinematics.git`
2. Install dependencies:
   `pip install numpy matplotlib`
3. Run the demonstration with files in trajectory_examples:
   `python spiral.py`

## 📊 Results
The engine successfully executes a high-fidelity Spiral and Figure-8 trajectory with a Euclidean error margin of $< 10^{-6}$ meters, demonstrating high numerical stability.