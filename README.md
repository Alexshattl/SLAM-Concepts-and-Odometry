[SLAM Concepts and Odometry.md](https://github.com/user-attachments/files/36749717/SLAM.Concepts.and.Odometry.md)
# SLAM-Concepts-and-Odometry
SLAM: concepts, odometry, observation and correction 

**S I M U L T A N E O U S L O C A L I Z A T I O N A N D M A P P I N G** 

# **SLAM: Concepts, Odometry Types, Observation and Correction** 

An illustrated technical introduction 

This document explains how a robot can build a map of an unknown environment while keeping track of its own position inside it. It covers the basic concepts, the three main families of odometry (LiDAR, visual and multi-sensor fusion), how observations are modelled, and how the estimate is corrected and updated. All figures were generated for this document from simulated data, so they illustrate the ideas rather than report benchmark results. 

**In one sentence** 

SLAM estimates the robot trajectory and the map jointly, using only onboard sensors: odometry predicts where the robot moved, observations of the environment correct that prediction, and loop closures remove the accumulated drift. 

##### **Contents** 

1. Basic concepts 

2. Types of odometry: LiDAR SLAM, Visual SLAM, Multi-sensor fusion 

3. Observation 

4. Correction and update 

5. Summary 

Page 1 

SLAM: concepts, odometry, observation and correction 

## **1. Basic concepts** 

SLAM solves a chicken-and-egg problem. To know where the robot is, you need a map; to build a map, you need to know where the robot is. SLAM estimates both at once, with no GPS and no prior map. 

### The SLAM problem: pose and map are unknown together 



<!-- Start of picture text -->
2<br>1 start<br>0<br>y [m]<br>-1<br>accumulated<br>drift<br>-2<br>-3<br>-4 -2 0 2 4<br>×[m]<br>True trajectory (unknown) Odometry-only estimate (drifts) Landmarks (map)<br><!-- End of picture text -->

**Figure 1.** _The SLAM problem. The true path (green) is unknown. Odometry alone (red dashed) drifts, and its uncertainty ellipses grow. Landmark observations (blue lines) are what constrain the estimate._ 

##### **1.1 What is estimated** 

- **The robot trajectory** x ₀ … x ₜ : position and orientation over time, in 2D (x, y, θ) or 3D (six degrees of freedom). 

- **The map** m: a set of landmarks (sparse features), an occupancy grid, a point cloud or a mesh. 

Probabilistically, full SLAM computes the joint posterior over the whole trajectory and the map, given all observations z and controls (motion inputs) u: 

<mark>P( x₀:ₜ , m | z₁:ₜ , u₁:ₜ )</mark> 

Page 2 

SLAM: concepts, odometry, observation and correction 

##### **1.2 Core components** 

|**Component**|**Role**|**Typical form**|
|---|---|---|
|**Motion model**|Predicts the next pose from odometry or<br>control inputs|xₜ= f(xₜ₋₁, uₜ) + wₜ|
|**Observation**<br>**model**|Predicts what the sensor should measure<br>given pose and map|zₜ= h(xₜ, m) + vₜ|
|**Data association**|Decides which measurement belongs to<br>which map element|Nearest neighbour, gating,<br>descriptors|
|**Loop closure**|Recognizes a previously visited place to<br>cancel drift|Bag of words, scan context|
|**Back-end**|Finds the most consistent trajectory and<br>map|EKF, particle filter, pose graph,<br>bundle adjustment|



##### **1.3 Front-end and back-end** 

The **front-end** turns raw sensor data into measurements: feature extraction, scan matching, data association and place recognition. The **back-end** takes those measurements and computes the most consistent estimate. Figure 2 shows how the blocks connect. 

##### General SLAM pipeline 



<!-- Start of picture text -->
FRONT-END BACK-END<br>feedback: updated pose<br>Odometry Prediction Correction<br>(scan matching / VO) (motion model) (observation update)<br>Sensors<br>LiDAR · Camera Feature extraction<br>& data association<br>IMU · Wheels<br>Optimization<br>Loop closure<br>constraint Bundle adjustmentEKF  Pose graph /<br>Place recognition<br>Map + Trajectory<br><!-- End of picture text -->

**Figure 2.** _General SLAM pipeline. Odometry feeds the prediction step, observations feed the correction step, and loop closures add constraints that the optimizer uses to refine both map and trajectory._ 

Page 3 

SLAM: concepts, odometry, observation and correction 

## **2. Types of odometry** 

Odometry is incremental motion estimation: it measures how far the robot moved between two instants. It supplies the prediction of the SLAM front-end. Every odometry method drifts, because small errors add up, and this is exactly why SLAM combines it with mapping and loop closure. The three main families differ in the sensor they use. 

###### Three families of SLAM front-ends 



<!-- Start of picture text -->
LiDAR SLAM Visual SLAM Sensor fusion<br>Laser scanner (2D/3D) Mono / stereo / RGB-D Camera/LiDAR + IMU (+GNSS)<br>Scan matching: ICP / NDT Features (ORB) or photometric Preintegration + factors<br>Occupancy grid / point cloud Reprojection error Tightly / loosely coupled<br>LOAM, Cartographer ORB-SLAM3, DSO VINS-Mono, LIO-SAM<br><!-- End of picture text -->

**Figure 3.** _The three families of SLAM front-ends and a representative example algorithm for each._ 

##### **2.1 LiDAR SLAM** 

A LiDAR measures the distance to surfaces by timing laser pulses, producing a 2D scan or a 3D point cloud with accurate geometry. LiDAR odometry estimates the rigid transform that aligns each scan with the previous one or with the map ( **scan matching** ). 

- **Methods:** ICP (Iterative Closest Point), NDT (Normal Distributions Transform), and feature-based matching of edge and planar points (LOAM, LeGO-LOAM). 

- **Map:** 2D occupancy grid (GMapping, Cartographer) or 3D point cloud and voxel map. 

- **Strengths:** precise geometry, long range, independent of lighting. 

- **Weaknesses:** high cost, degeneracy in featureless geometry such as long corridors or open fields, no texture or semantics, motion distortion with spinning sensors. 

- **Examples:** LOAM, LIO-SAM (with IMU), FAST-LIO2, Cartographer. 



<!-- Start of picture text -->
A single 2D LiDAR scan (360°) Resulting occupancy grid<br>7 black = occupied · white = free · grey = unknown<br>6<br>6<br>5 5<br>[m] 4 4<br>y3 3<br>2 2 ▲<br>1 wonhtnhuth n toto<br>1<br>0<br>0<br>0 2 4 6 8 10 0 2 4 6 8 10<br>× [m] × [m]<br><!-- End of picture text -->

**Figure 4.** _Left: one simulated 2D LiDAR scan (red points are the measured wall hits). Right: the occupancy grid built from that scan, where black cells are occupied, white cells are free and grey cells are still unknown._ 

Page 4 

SLAM: concepts, odometry, observation and correction 

##### **2.2 Visual SLAM (vSLAM)** 

Visual SLAM uses a monocular, stereo or RGB-D camera. Visual odometry estimates 

camera motion from how the image changes between frames. 

- **Feature-based (indirect):** detect and match keypoints (ORB, SIFT) and minimize the reprojection error. Example: ORB-SLAM3. 

- **Direct:** minimize the photometric error on pixel intensities, without explicit features. Examples: LSD-SLAM, DSO. 

- **Strengths:** cheap, light, and rich appearance data that helps place recognition and semantics. 

- **Weaknesses:** scale ambiguity with a single camera, sensitivity to lighting, motion blur and textureless scenes, and a high computing load. 

##### Frame t: detected keypoints (synthetic scene) Frame t+1: matched keypoints (lines) 



<!-- Start of picture text -->
C 0 e<br><!-- End of picture text -->

**Figure 5.** _Feature tracking between two consecutive frames of a synthetic scene. Red circles are detected keypoints and green lines are their matches. The displacement of the matches is what visual odometry converts into camera motion._ 

##### **2.3 Multi-sensor and sensor-fusion SLAM** 

Fusion combines complementary sensors: camera and IMU (visual-inertial), LiDAR and IMU, LiDAR, camera and IMU together, plus wheel encoders, GNSS or radar. The IMU gives high-rate motion and the gravity direction, and it resolves the monocular scale. Cameras or LiDAR then bound the IMU drift. 

- **Tightly coupled:** raw measurements enter one shared optimization or filter, for example IMU preintegration factors together with visual or LiDAR factors. It is more accurate and more robust. 

- **Loosely coupled:** separate estimators run first and only their outputs are fused. It is simpler but discards information. 

- **Weaknesses:** requires careful calibration (extrinsics and time synchronization) and has higher complexity and cost. 

- **Examples:** VINS-Mono, ORB-SLAM3 (visual-inertial), LIO-SAM, LVI-SAM, R3LIVE. 

Page 5 

SLAM: concepts, odometry, observation and correction 

##### **2.4 Comparison** 

||**LiDAR**|**Visual**|**Fusion**|
|---|---|---|---|
|**Cost**|High|Low|Medium to high|
|**Geometric accuracy**|High|Medium to high|Highest|
|**Lighting sensitivity**|None|High|Low|
|**Robustness**|Medium|Low to medium|High|
|**Semantic information**|Low|High|Medium to high|
|**Typical failure**|Featureless geometry|Darkness, blur, no<br>texture|Bad calibration or sync|





<!-- Start of picture text -->
Qualitative comparison (5 = best) LiDAR<br>Visual<br>robustnessLighting Low cost Fusion<br>Semantic Geometric<br>richness accuracy<br>Scale<br>observability Robustness<br><!-- End of picture text -->

**Figure 6.** _Qualitative comparison of the three families (5 is best). The scores are an editorial summary of typical behaviour, not measured data._ 

Page 6 

SLAM: concepts, odometry, observation and correction 

## **3. Observation** 

An observation is a sensor measurement of the environment relative to the robot at time t. What is measured depends on the sensor: 

|**Sensor**|**Raw observation**|**Residual used in the optimization**|
|---|---|---|
|**LiDAR**|Range and bearing to surface points|Point-to-point or point-to-plane distance<br>after alignment|
|**Camera**|Pixel coordinates of features, or<br>intensity patterns|Reprojection error (or photometric error)|
|**Stereo / RGB-D**|Pixel coordinates plus depth|Reprojection error plus depth residual|
|**IMU**|Acceleration and angular velocity|Preintegrated motion error between<br>keyframes|



Each observation is tied to the state by the observation model, where v ₜ is measurement noise, usually Gaussian with covariance R: 

<mark>zₜ = h( xₜ , mᵢ ) + vₜ ,    vₜ ~ N( 0 , R )</mark> 

The difference between the real measurement and the predicted one is the **innovation** (or residual). It is the quantity that drives the correction: 

<mark>yₜ = zₜ − h( xₜ|ₜ₋₁ , m</mark> ̂ ̂ <mark>)</mark> 

For vision, the residual is the **reprojection error** : the pixel distance between where a 3D landmark projects and where it was actually seen. For LiDAR, it is the distance between matched points or surfaces after alignment. **Data association** is essential here: a wrongly matched observation produces a wrong innovation and can make the filter diverge. 

Page 7 

SLAM: concepts, odometry, observation and correction 

## **4. Correction and update** 

SLAM alternates between two phases. In the **prediction** (time update), the state is propagated with the motion model and the uncertainty grows because odometry is noisy. In the **correction** (measurement update), the new observation is fused and the uncertainty shrinks. 

##### **4.1 Prediction** 



<!-- Start of picture text -->
x̂ₜ|ₜ₋₁ = f( x̂ₜ₋₁ , uₜ )<br>Pₜ|ₜ₋₁ = F · Pₜ₋₁ · Fᵀ + Q<br><!-- End of picture text -->

##### **4.2 Correction (EKF-SLAM)** 



<!-- Start of picture text -->
S = H · Pₜ|ₜ₋₁ · Hᵀ + R              (innovation covariance)<br>K = Pₜ|ₜ₋₁ · Hᵀ · S⁻¹                  (Kalman gain)<br>x̂ₜ = x̂ₜ|ₜ₋₁ + K · y                  (state update)<br>Pₜ = ( I − K · H ) · Pₜ|ₜ₋₁            (covariance update)<br><!-- End of picture text -->

F and H are the Jacobians of the motion and observation models, and Q is the process noise. The Kalman gain K decides how much to trust the observation compared with the prediction: a precise sensor (small R) gives a large K and a strong correction. 



<!-- Start of picture text -->
Fusion of prediction and observation Uncertainty: grows in prediction, drops on update<br>Prediction (prior) Correction with observation<br>0.6 Observation 2.5<br>Correction (posterior)<br>0.5<br>2.0<br>P<br>0.4 posterior is narrower:<br>uncertainty shrinks 1.5<br>0.3<br>1.0<br>0.2<br>pose variance<br>probab i lty density<br>0.1 0.5<br>0.0<br>0.0<br>-2 0 2 4 6 8 0 10 20 30 40<br>position [m] time step<br><!-- End of picture text -->

**Figure 7.** _Left: one-dimensional fusion. The posterior is narrower than both the prediction and the observation. Right: the pose variance grows during prediction and drops at each correction._ 

Page 8 

SLAM: concepts, odometry, observation and correction 

##### **4.3 Other back-ends** 

- **Particle filters (FastSLAM, GMapping):** each particle is a trajectory hypothesis, weighted by the likelihood of the observation and then resampled. 

- **Graph-based (pose graph, factor graph):** poses are nodes and measurements are constraints between them. The back-end minimizes the sum of squared residuals Σ‖rᵢ‖²_Σ with Gauss-Newton or Levenberg-Marquardt, using libraries such as g2o, GTSAM or Ceres. This is the dominant modern approach. 

#### Factor graph: variables (poses, landmarks) linked by measurement factors 



<!-- Start of picture text -->
loop-closure factor<br>odometry / IMU factors<br>x0 x1 x2 x3 x4<br>observation<br>factors<br>landmark variable<br>pose variable 10 12<br><!-- End of picture text -->

**Figure 8.** _Factor graph: pose variables (blue) and landmark variables (orange) connected by odometry, observation and loop-closure factors. Optimization finds the values that best satisfy all factors at once._ 

Page 9 

SLAM: concepts, odometry, observation and correction 

##### **4.4 Loop closure** 

When the robot recognizes a place it has visited before (with a bag-of-words image index or a scan descriptor such as Scan Context), a new constraint is added between the current pose and the old one. The whole trajectory and map are then re-optimized, which distributes the error and removes the accumulated drift. 



<!-- Start of picture text -->
Why loop closure matters (simulated 10 m square loop)<br>Ground truth Odometry only: drift After loop closure<br>12<br>10<br>8<br>6<br>y [m] 4<br>2<br>0<br>-2 gap 2.4 m<br>-2.5 0.0 2.5 5.0 7.5 10.0 -2.5 0.0 2.5 5.0 7.5 10.0 -2.5 0.0 2.5 5.0 7.5 10.0<br>x[m] ×[m] ×[m]<br><!-- End of picture text -->

**Figure 9.** _A simulated 10 m square loop. With odometry only, the end point does not return to the start. After the loop-closure correction the trajectory is closed._ 



<!-- Start of picture text -->
Pose-graph SLAM (nodes = poses, edges = constraints)<br>Before: odometry edges only<br><!-- End of picture text -->



<!-- Start of picture text -->
Before: odometry edges only After: loop-closure constraint optimized<br>0<br>5 2<br>6<br>0 6 0<br>0<br>loop edgeviolated 0. all constraintsbalanced<br>8<br>8<br>12<br>0<br>10 9 12<br>10 1<br><!-- End of picture text -->

**Figure 10.** _Pose-graph view of the same idea. Before optimization the loop edge (orange) is violated. After optimization all constraints are balanced and the loop is consistent._ 

##### **4.5 Local and global optimization** 

Local bundle adjustment or sliding-window optimization keeps the system real-time by refining only recent poses and nearby map elements. Global optimization runs after a loop closure and corrects the entire map. 

Page 10 

SLAM: concepts, odometry, observation and correction 

## **5. Summary** 

The complete flow of a SLAM system can be read as a loop: 

**Pipeline** 

Sensor data → front-end (odometry, feature extraction, association) → prediction → observation → correction and update → loop-closure detection → back-end optimization → updated pose and map. 

Key points to remember: 

1. Odometry gives a fast but drifting prediction. Observations give absolute constraints that correct it. 

2. LiDAR gives the best geometry, cameras give the cheapest and richest information, and fusion gives the best robustness. 

3. The innovation (residual) is the link between observation and correction. The Kalman gain, or the weights of the optimization, balance trust between prediction and measurement. 

4. Loop closure is what makes the global map consistent. Without it, any odometry drifts without bound. 

##### **Glossary** 

|**Term**|**Meaning**|
|---|---|
|**Odometry**|Incremental estimate of motion between two instants|
|**Scan matching**|Aligning two LiDAR scans to find the relative motion|
|**Innovation**|Difference between the actual and the predicted measurement|
|**Reprojection error**|Pixel distance between a projected 3D point and its observed location|
|**Data association**|Matching each measurement to the map element that produced it|
|**Loop closure**|Recognizing a revisited place and adding a constraint to cancel drift|
|**Bundle adjustment**|Joint optimization of camera poses and 3D points that minimizes<br>reprojection error|
|**Preintegration**|Summarizing many IMU samples between keyframes into one motion factor|



Page 11 

