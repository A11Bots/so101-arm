# SO-101 arm: kinematics and shoulder torque

This project is my step-by-step engineering study of 
the SO-101, an open-source, 3D-printed robot arm. 
I am passionate about control theory and have always 
been fascinated by robots. I work in controls design 
for transit systems and want to move into robotics, 
so I'm deriving the math myself instead of only 
assembling a kit. It's also a way to rebuild the 
robotics/intuition and coding skills from my master's degree.

So far I've modeled the arm from the side, calculated
where the fingertip goes and how much torque the 
shoulder needs, and used that to choose a motor. 
The physical arm isn't built yet. Next is inverse 
kinematics.



## Forward kinematics
Forward kinematics finds the position of each joint of a robot arm 
for a chosen set of joint angles, θ (theta). I calculated the x and 
y coordinates of each joint and the end effector using 
trigonometry: each link contributes length × cos θ across and length
× sin θ up, and summing them gives the end effector's position.

The point I had to remember is that each joint's θ is measured relative
to the link before it. For example, the elbow's θ is measured from the 
direction of the upper arm, so each link's angle from level is a running
total of the joint angles.

I solved θ₁ = 60°, θ₂ = −60°, θ₃ = 0° by hand and got (352.4, 100.46) mm.
I then wrote the tip_position function myself in Python, with Claude coaching
me. It returned the same point and passed the file's three checks: the arm 
straight out (410.4 mm across), straight up (410.4 mm up), and the zero pose 
from the official SO-101 model.

## Shoulder torque
Torque is weight × horizontal distance from the joint. Holding a broom out 
level by one end, you feel it twist in your hand; standing it upright on 
your palm, you still feel the weight, but nothing twists. The same is 
true for the arm: reaching out costs the shoulder the most torque, and 
pointing straight up costs almost none, because the weight then presses 
down through the joint instead.

Each link's weight acts at its own center of mass, so each one gets its
own distance from the shoulder. I worked out the worst case by hand, 
with the arm straight out and no payload:

Link masses and center-of-mass positions come from TheRobotStudio's official SO-101 model (URDF file).

| Link | Mass | Distance from shoulder | Torque |
|---|---|---|---|
| Upper arm | 103 g | 89.2 mm | 90.1 N·mm |
| Forearm | 104 g | 214.1 mm | 218.4 N·mm |
| Hand and gripper | 178 g | 318.1 mm | 555.5 N·mm |
| **Total** | **385 g** | | **864 N·mm (0.864 N·m)** |

Torque for each link = mass × 9.81 m/s² (gravity) × distance from the shoulder.

The hand and gripper make up 46% of the arm's mass but 64% of the shoulder torque,
because they sit furthest from the shoulder. That's why real robot arms keep their 
wrists and grippers light., because it sits furthest out. That's why real robot
arms keep their wrists and grippers light.

I then wrote the shoulder_torque function to work at any pose: when a link
tilts, only its horizontal part counts, using each link's own angle.
With a 100 g payload, the worst case rises to 1.27 N·m. The plot shows every
reachable point, colored by the torque the shoulder needs there.

Where the arm can reach, and the torque it takes

The original checks only tested a straight arm, where every link is at the
same angle, so they couldn't catch a mistake in which angle each link uses.
I added a check with the arm bent at θ₁ = 60°, θ₂ = −60°, θ₃ = 0°, which expects 1.004 N·m.

![Where the arm can reach, and the torque it takes](so101_workspace.png)

## Motor choice
I chose the 12 V STS3215 servo, rated at 30 kg·cm stall torque (2.94 N·m), over
the 7.4 V version (16.5 kg·cm, 1.62 N·m). My worst case of 1.27 N·m uses 43% of
the 12 V servo's stall torque, but 78% of the 7.4 V one's. A common rule of 
thumb is to keep steady loads under about half of stall to avoid overheating, 
and the 7.4 V servo is already past that with no payload. All six servos will 
be 12 V, since they share one power line.


## What I got wrong
On my first try at the torque, I multiplied the whole arm's mass by the full arm
length and got 1550 N·mm. That treats the arm as one lump at the fingertip. Each
link's weight acts at its own center of mass, so each needs its own distance. 
Then my second mistake was I measured the forearm's and hand's distances from their
own joints instead of from the shoulder. Fixing both gave 864 N·mm, which matched 
the expected value.

## Credits

The arm is TheRobotStudio's open-source SO-101 design, developed with Hugging Face: https://github.com/TheRobotStudio/SO-ARM100.
The link lengths and masses come from their official model.

Claude (AI) created the starter file, including the checks that verify my results, 
and coached me through the math by asking questions rather than giving answers. 
I solved the poses by hand and wrote both functions, `tip_position` and `shoulder_torque`, myself.