# Coordinate System
## Side View
<img width="780" height="233" alt="image" src="https://github.com/user-attachments/assets/760a4d4e-5607-48f1-ac3f-c9c4870414e4" /><br>

## Top View
<img width="466" height="396" alt="image" src="https://github.com/user-attachments/assets/603db016-d511-45b4-ad42-4798ec4bcf2c" /><br>


# Inverse Kinematics Calculations
## Hip Positional
Starting from the hip angle, looking towards the front of the robot
<img width="1215" height="418" alt="image" src="https://github.com/user-attachments/assets/30d7837e-0a59-4255-83c5-99ef71779626" /><br>
h_distance: constant from the robot design, how far the hip axis of rotation is from the foot <br>
Z: The input height to this kinematic equation <br>
inner_leg_length = pythagorean_hypotenuse(h_distance+X, Z) <br>
outer_leg_length = pythagorean_side(inner_leg_length, h_distance)<br>
Red angle = hip_angle_a = atan((h_distance + X) / Z) <br>
Yellow angle = hip_angle_b = atan(outer_leg_length, h_distance)<br>
Hip_angle = Red angle + Yellow angle

## Knee + Ankle Positional
Side View, Hip + Ankle Angles
<img width="1320" height="483" alt="image" src="https://github.com/user-attachments/assets/d8dd852a-1e2b-4d23-8a22-27d8ba6cce30" /><br>
outer_leg_length_side: pythagorean_hypotenuse(abs(Y), outer_leg_length)<br>
Knee Angles:<br>
if Y == 0<br>
- knee_angle = 90+law_of_cosines(a_length, outer_leg_length_side, b_length)<br>

else if(Y > 0)<br>
- knee_angle_a (green) = atan(Y, outer_leg_length)<br>
- knee_angle_b (orange) = law_of_cosines(a_length, outer_leg_length_side, b_length)<br>
- knee_angle = 90+knee_angle_b-knee_angle_a <br>

else if(Y < 0)<br>
- knee_angle_a (green) = atan(abs(Y), outer_leg_length)<br>
- knee_angle_b (orange) = law_of_cosines(a_length, outer_leg_length_side, b_length)<br>
- knee_angle = 90+knee_angle_b+knee_angle_a <br>
<br>

Ankle_angle (blue) = law_of_cosines(a_length, b_length, outer_leg_length_side)

## Pitch
<img width="1311" height="483" alt="image" src="https://github.com/user-attachments/assets/c30aeb60-d4d5-462a-996f-ef16b9912985" /><br>
Red Angle: Given Pitch Angle <br>
adjusted_half_body_length =  body_length/2*acos(abs(pitch))<br>
pitch_height_adjustment = pythagorean_side(body_length/2, adjusted_half_body_length)<br>

<br><br>
if (leg == 'A' or leg == 'B') <br>
- Z += pitch_height_adjust <br>

else <br>
- Z -= pitch_height_adjust <br>

<br><br>
if(pitch > 0) <br>
- Y-= body_length/2 - adjusted_half_body_length <br>

else <br>
- Y+= body_length/2 - adjusted_half_body_length <br>



## Roll
<img width="946" height="660" alt="image" src="https://github.com/user-attachments/assets/779ccb5c-a9f7-445b-9c60-f2afa5030e88" /> <br>
Green Angle: Given Roll Angle <br>
adjusted_half_body_width =  body_width/2*acos(abs(roll))<br>
roll_height_adjustment = pythagorean_side(body_width/2, adjusted_half_body_width) <br>

<br><br>
if (leg == 'B' or leg == 'D') <br>
- Z += roll_height_adjust <br>

else <br>
- Z -= roll_height_adjust <br>

<br><br>
if(roll > 0) <br>
- X-= body_width/2 - adjusted_half_body_width <br>

else <br>
- X+= body_width/2 - adjusted_half_body_width <br>


## Yaw
<img width="649" height="840" alt="image" src="https://github.com/user-attachments/assets/04d458dc-5457-415a-bc0f-68a6abedd13f" /><br>
x_yaw_adjust =  tan(abs(yaw)*(body_length/2)<br>
y_yaw_adjust =tan(abs(yaw))*(body_width/2)<br>

if(yaw < 0)
- x_yaw_adjust = -x_yaw_adjust
- y_yaw_adjust = -y_yaw_adjust

<br><br>
if(leg == 'A') <br>
- X -= x_yaw_adjust <br>
- Y += y_yaw_adjust <br>

else if(leg == 'B') <br>
- X += x_yaw_adjust <br>
- Y -= y_yaw_adjust <br>

else if(leg == 'C') <br>
- X -= x_yaw_adjust <br>
- Y += y_yaw_adjust <br>

else if(leg == 'D') <br>
- X += x_yaw_adjust <br>
- Y += y_yaw_adjust <br>


