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
```rs
//hip
        let inner_leg_length = pythagorean_hypotenuse(self.leg.get_h_distance() + temp_x, temp_z);
        //println!("inner_leg_length: {}", inner_leg_length);
        
        //fn pythagorean_side(a: f32, c: f32) -> f32 {
        let outer_leg_length = pythagorean_side(self.leg.get_h_distance(), inner_leg_length);
        //println!("outer_leg_length: {}", outer_leg_length);
        
        
        let hip_angle_a = ((self.leg.get_h_distance() + temp_x) / temp_z).atan();
        //println!("hip_angle_a: {}", radians_to_degrees(hip_angle_a));
        let hip_angle_b = (outer_leg_length / self.leg.get_h_distance()).atan();
        //println!("hip_angle_b: {}", radians_to_degrees(hip_angle_b));
        
        hip_angle = radians_to_degrees(hip_angle_a + hip_angle_b);
```

## Knee + Ankle Positional
Side View, Hip + Ankle Angles
<img width="1320" height="483" alt="image" src="https://github.com/user-attachments/assets/d8dd852a-1e2b-4d23-8a22-27d8ba6cce30" /><br>
```rs
//knee and ankle
        let outer_leg_length_side = pythagorean_hypotenuse(temp_y.abs(), outer_leg_length);

        if temp_y == 0.0 {
            knee_angle = 90.0
                + radians_to_degrees(law_of_cosines(
                    self.leg.get_a_length(),
                    outer_leg_length_side,
                    self.leg.get_b_length(),
                ));
        } else if temp_y > 0.0 {
            let knee_angle_a = (temp_y / outer_leg_length).atan();
            let knee_angle_b = law_of_cosines(
                self.leg.get_a_length(),
                outer_leg_length_side,
                self.leg.get_b_length(),
            );
            knee_angle = 90.0 + radians_to_degrees(knee_angle_b - knee_angle_a);
        } else {
            let knee_angle_a = (temp_y.abs() / outer_leg_length).atan();
            let knee_angle_b = law_of_cosines(
                self.leg.get_a_length(),
                outer_leg_length_side,
                self.leg.get_b_length(),
            );
            knee_angle = 90.0 + radians_to_degrees(knee_angle_a + knee_angle_b);
        }
```

Ankle_angle (blue) <br>
```rs
ankle_angle = radians_to_degrees(law_of_cosines(
            self.leg.get_a_length(),
            self.leg.get_b_length(),
            outer_leg_length_side,
        ));
```

## Pitch
<img width="1311" height="483" alt="image" src="https://github.com/user-attachments/assets/c30aeb60-d4d5-462a-996f-ef16b9912985" /><br>
Red Angle: Given Pitch Angle <br>

<br><br>
```rs
if self.leg.get_name() == 'A' ||  self.leg.get_name() == 'B' {
            if self.pitch > 0.0{
                temp_z += pitch_height_adjustment;
            } else {
                temp_z -= pitch_height_adjustment;
            }
        }else {
            if self.pitch > 0.0{
                temp_z -= pitch_height_adjustment;
            } else {
                temp_z += pitch_height_adjustment;
            }
        }
        
        if self.pitch > 0.0 {
            temp_y -= BODY_LENGTH/2.0 - adjusted_half_body_length;
        }else{
            temp_y += BODY_LENGTH/2.0 - adjusted_half_body_length;
        }
```




## Roll
<img width="946" height="660" alt="image" src="https://github.com/user-attachments/assets/779ccb5c-a9f7-445b-9c60-f2afa5030e88" /> <br>
Green Angle: Given Roll Angle <br>
```rs
let adjusted_half_body_width = (BODY_WIDTH/2.0)*self.roll.abs().cos();
        
        //fn pythagorean_side(a: f32, c: f32) -> f32 {
        let roll_height_adjustment = pythagorean_side(adjusted_half_body_width, BODY_WIDTH/2.0);
        
        
        if self.leg.get_name() == 'A' ||  self.leg.get_name() == 'C' {
            if self.roll > 0.0 {
            	temp_x -= BODY_WIDTH/2.0 - adjusted_half_body_width;
            	temp_z += roll_height_adjustment;
            }else{
            	temp_x+= BODY_WIDTH/2.0 - adjusted_half_body_width;
            	temp_z -= roll_height_adjustment;
            }
        } else {
            if self.roll > 0.0 {
            	temp_x+= BODY_WIDTH/2.0 - adjusted_half_body_width;
            	temp_z -= roll_height_adjustment;
            }else{
            	temp_x-= BODY_WIDTH/2.0 - adjusted_half_body_width;
            	temp_z += roll_height_adjustment;
            }
        }
```


## Yaw
<img width="649" height="840" alt="image" src="https://github.com/user-attachments/assets/04d458dc-5457-415a-bc0f-68a6abedd13f" /><br>
```rs
let mut x_yaw_adjust = self.yaw.abs().tan()*(BODY_LENGTH/2.0);
        let mut y_yaw_adjust = self.yaw.abs().tan()*(BODY_WIDTH/2.0);
        
        if self.yaw < 0.0 {
        	x_yaw_adjust = -x_yaw_adjust;
        	y_yaw_adjust = -y_yaw_adjust;
        }
        
        match self.leg.get_name() {
            'A' => { temp_x -= x_yaw_adjust; temp_y += y_yaw_adjust; },
            'B' => { temp_x += x_yaw_adjust; temp_y -= y_yaw_adjust; },
            'C' => { temp_x -= x_yaw_adjust; temp_y += y_yaw_adjust; },
            'D' => { temp_x += x_yaw_adjust; temp_y += y_yaw_adjust; },
            _ => {}
        }
```


