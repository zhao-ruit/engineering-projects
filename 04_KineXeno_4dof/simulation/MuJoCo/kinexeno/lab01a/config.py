"""SI, J1-J4. CAD zero assembly aligned with the fixed base."""
import numpy as np

NAMES = ('waist_joint', 'shoulder_joint', 'elbow_joint', 'wrist_gripper_joint')
AXES = np.array([[0,0,-1]] + [[1,0,0]]*3)
Z = np.array([.127,.085,.150,.130])  # CAD parent translations
SHOULDER = Z[:2].sum()
WORLD = {'flange': np.array([0.,0.,.552]), 'tcp': np.array([0.,0.,.622])}
TOOL = WORLD['tcp'][2] - Z.sum()
LIMITS = np.radians([[-135,135],[-45,90],[-90,90],[-90,90]])  # stable
KP = np.array([8,140,55,10])
KV = np.array([.25,6,1.70,.22])
TORQUE = np.array([6.20,8.82,3.53,.61])  # provisional Nm
SPEED = np.array([.5,.5,1.,1.])  # provisional rad/s
DT = .001
# Hardware references only. No measurements available.
RATIO = np.array([15,15,6,3])
HOLD_NM = np.array([.59,.84,.84,.29])
MICROSTEP, MOTOR_PPR = 8, 1600
OUTPUT_PPR = MOTOR_PPR * RATIO
INCREMENT = 2*np.pi / OUTPUT_PPR
DRIVER, SUPPLY_V = 'TB6600-type', 12
CURRENT_LABELS = (2,2.2)  # possibly A, unverified
