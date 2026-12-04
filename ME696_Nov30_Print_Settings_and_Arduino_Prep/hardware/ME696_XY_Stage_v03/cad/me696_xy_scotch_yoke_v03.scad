/* ME696 X-Y positioning stage v0.3, 2026-12-03
   Prototype / fit-check CAD, not load-tested and not a commercial safety design.
   All units mm. Intended for two DS3245SG positional servos with original horns.
   Motion principle: orthogonal Scotch yokes (servo crank pins in transverse slots).
   Rotor stand and N52 containment are separate v0.2 prints.
   Bed: <= 240 x 226 mm for Bambu X1C (check exclusion zones).
   Part selection CLI: openscad -o stl/x_base.stl -D 'part="x_base"' file.scad
*/
$fn = 48;
part="assembly";

// REQUIRES physical measurement/fit test; actual servo horn hardware not verified.
fit_gap=0.65;        // slider edge clearance at each guide wall (PETG starting value)
retainer_gap=0.40;   // gap above carriage top (not vertical constraint)
base_x=240; base_y=226; base_t=6;
x_car_x=190; x_car_y=198; plate_t=6;
y_car_x=138; y_car_y=166;
wall_w=10; wall_h=20.6;
x_guide_inner_y=x_car_y/2+fit_gap;
y_guide_inner_x=y_car_x/2+fit_gap;
x_plate_z=base_t+14.2; // 20.2
x_wall_z=base_t+wall_h; //26.6; plate top 26.2
x_cap_z=x_wall_z;
y_plate_z=x_plate_z+plate_t+14.0; //40.2
y_wall_z=x_plate_z+plate_t+wall_h; //46.8
y_cap_z=y_wall_z;
runner_h=14.0; // x carriage runners bottom z6.2; y carriage runners bottom z26.2

x_servo=[-65,-40]; // shaft centers; X motor fixed to base
// Y motor rides on X carriage and passes through the clearance window in base
y_servo=[0,40];
crank_radius=12;
yoke_width=8.4;  // print + rolling pin clearance (roller nominal 7.0 mm)
yoke_length=40; // transverse travel for 12 mm crank radius + clearance

// utility modules
module slot2d(total,d) { hull() { translate([-(total-d)/2,0]) circle(d=d); translate([(total-d)/2,0]) circle(d=d); } }
module cut_slot(x,y,z,total,d,h,angle=0){translate([x,y,z]) rotate([0,0,angle]) linear_extrude(height=h) slot2d(total,d);}
module cassette_bolt_pattern(cx,cy,z,h,d=4.4){
  for(dx=[-46,46],dy=[-25,25]) translate([cx+dx,cy+dy,z]) cylinder(d=d,h=h);
}
module stand_bolt_pattern(z,h){
  // Reuses actual v0.2 stand slots: x +/-46; y -23 and +46
  for(x=[-46,46],y=[-23,46]) cut_slot(x,y,z,14,4.8,h,0);
}
module runner_pattern_x(z,h,d=3.5){for(y=[-87,87],x=[-35,0,35]) translate([x,y,z]) cylinder(d=d,h=h);}
module runner_pattern_y(z,h,d=3.5){for(x=[-60,60],y=[-35,0,35]) translate([x,y,z]) cylinder(d=d,h=h);}

module x_base(){
  difference(){
    union(){
      translate([-base_x/2,-base_y/2,0]) cube([base_x,base_y,base_t]);
      // Y guide walls for carriage translating along X.
      for(s=[-1,1]) translate([-base_x/2,s*(x_guide_inner_y+wall_w/2)-wall_w/2,base_t])
        cube([base_x,wall_w,wall_h]);
    }
    // X motor body access: assumes shell x[-25,+34], y +/-17 from shaft.
    translate([x_servo[0]-25,x_servo[1]-18,-.1]) cube([59,36,base_t+.2]);
    // Swept clearance for the Y motor as the entire X platform translates (+/-16 x).
    translate([-43,17,-.1]) cube([91,48,base_t+.2]);
    // Four foot fixing holes, M4 through.
    for(x=[-109,109],y=[-101,101]) translate([x,y,-.1]) cylinder(d=4.4,h=base_t+.2);
    // Base mounting for cassette X (4 bolts).
    cassette_bolt_pattern(x_servo[0],x_servo[1],-.1,base_t+.2);
    // X rail cap M3 pilot holes (12 mm down from top of walls).
    for(y=[-1,1],x=[-85,-28,28,85])
      translate([x,y*(x_guide_inner_y+wall_w/2),x_wall_z-13]) cylinder(d=2.6,h=13.2);
  }
}
module x_carriage(){
  difference(){
    union(){
      translate([-x_car_x/2,-x_car_y/2,0]) cube([x_car_x,x_car_y,plate_t]);
      // Top-stage Y guide walls; provide Y sliding direction.
      for(s=[-1,1]) translate([s*(y_guide_inner_x+wall_w/2)-wall_w/2,-90,plate_t])
        cube([wall_w,180,wall_h]);
    }
    // X scotch yoke's TRANSVERSE slot in Y direction.
    cut_slot(x_servo[0],x_servo[1],-.1,yoke_length,yoke_width,plate_t+.2,90);
    // Movable Y servo body opening.
    translate([y_servo[0]-25,y_servo[1]-18,-.1]) cube([59,36,plate_t+.2]);
    cassette_bolt_pattern(y_servo[0],y_servo[1],-.1,plate_t+.2);
    // X support runner through bolts.
    runner_pattern_x(-.1,plate_t+.2);
    // Y-rail cap top pilots (4 per side, stop at cap floor).
    for(s=[-1,1],y=[-76,-26,26,76])
      translate([s*(y_guide_inner_x+wall_w/2),y,plate_t+wall_h-13]) cylinder(d=2.6,h=13.2);
  }
}
module y_carriage(){
  difference(){
    translate([-y_car_x/2,-y_car_y/2,0]) cube([y_car_x,y_car_y,plate_t]);
    // Y servo scotch yoke's transverse slot in X direction.
    cut_slot(y_servo[0],y_servo[1],-.1,yoke_length,yoke_width,plate_t+.2,0);
    stand_bolt_pattern(-.1,plate_t+.2);
    runner_pattern_y(-.1,plate_t+.2);
  }
}
// X and Y slide supports are bolted underneath the carriages from above.
module x_runner(){
  difference(){
    translate([-85,-4.5,0]) cube([170,9,runner_h]);
    for(x=[-35,0,35]) translate([x,0,-.1]) cylinder(d=3.5,h=runner_h+.2);
  }
}
module y_runner(){
  difference(){
    translate([-4.5,-73,0]) cube([9,146,runner_h]);
    for(y=[-35,0,35]) translate([0,y,-.1]) cylinder(d=3.5,h=runner_h+.2);
  }
}
module x_rail_cap(){
  // Separately printable overhanging retainer; 226 long, 17 wide x 4 thick.
  difference(){
    translate([-113,-12,0]) cube([226,17,4]);
    // Centerline 5 mm from outside edge: y=0 here
    for(x=[-85,-28,28,85]) translate([x,0,-.1]) cylinder(d=3.4,h=4.2);
  }
}
module y_rail_cap(){
  difference(){
    translate([-12,-89,0]) cube([17,178,4]);
    for(y=[-76,-26,26,76]) translate([0,y,-.1]) cylinder(d=3.4,h=4.2);
  }
}
module servo_cassette(){
  difference(){
    translate([-52,-31,0]) cube([104,62,6]);
    // Adjustable DS servo body pass-through; shaft reference assumed off-center.
    translate([-12.5,-12.5,-.1]) cube([45,25,6.2]);
    // DS3245SG rough body 40x20, mounting-hole spacing 49.5x10.
    // Assumes shaft is ~10 mm toward one end; rotate motor in window to match.
    // x = -14.75 and +34.75 are nominal screw centers relative to shaft.
    for(x=[-17.5,37.5],y=[-5,5]) cut_slot(x,y,-.1,8,3.4,6.2,0);
    // Mount cassette to stage; four M4 through holes.
    cassette_bolt_pattern(0,0,-.1,6.2);
  }
}
module crank_disk(){
  difference(){
    cylinder(d=36,h=5);
    translate([0,0,-.1]) cylinder(d=6.0,h=5.2); // original servo center screw access
    // Adjustable radial horn bolt slots r approx 7-12.5 (M2.5 bolts).
    for(a=[45,135,225,315]) rotate([0,0,a])
      translate([9.5,0,-.1]) linear_extrude(height=5.2) slot2d(9,3.0);
    translate([crank_radius,0,-.1]) cylinder(d=3.4,h=5.2); // M3 roller pin
  }
}
module pin_roller(){difference(){cylinder(d=7.0,h=6.0);translate([0,0,-.1])cylinder(d=3.4,h=6.2);}}
module shim2(){difference(){cylinder(d=22,h=2);translate([0,0,-.1])cylinder(d=6,h=2.2);}}
module shim4(){difference(){cylinder(d=22,h=4);translate([0,0,-.1])cylinder(d=6,h=4.2);}}
module foot(){
  difference(){
    union(){cylinder(d=23,h=53);cylinder(d=27,h=5);}
    translate([0,0,-.1]) cylinder(d=4.4,h=53.2);
    translate([0,0,49]) cylinder(d=8.4,h=4.2); // counterbore washer head
  }
}

// Preview only; exploded arrangement intentionally not a fit certification.
module assembly(){
  color([0.21,.52,.77]) x_base();
  for(s=[-1,1]){
    color([.1,.25,.42]) translate([0,s*(x_guide_inner_y+wall_w/2),x_cap_z])
      if(s==1) x_rail_cap(); else mirror([0,1,0]) x_rail_cap();
  }
  for(y=[-87,87]) color([.40,.44,.52]) translate([0,y,base_t+.2]) x_runner();
  color([.83,.85,.87]) translate([0,0,x_plate_z]) x_carriage();
  for(s=[-1,1]) color([.1,.25,.42])
    translate([s*(y_guide_inner_x+wall_w/2),0,y_cap_z])
      if(s==1) y_rail_cap(); else mirror([1,0,0]) y_rail_cap();
  for(x=[-60,60]) color([.42,.47,.56]) translate([x,0,x_plate_z+plate_t]) y_runner();
  color([.94,.73,.24]) translate([0,0,y_plate_z]) y_carriage();
  // Servo cassettes: shown as loose plates underneath, visual only.
  color([.73,.32,.26]) translate([x_servo[0],x_servo[1],-6]) servo_cassette();
  color([.73,.32,.26]) translate([y_servo[0],y_servo[1],x_plate_z-6]) servo_cassette();
  for(x=[-109,109],y=[-101,101]) color([.5,.55,.57]) translate([x,y,-53]) foot();
}

module full_layout(){
  assembly();
  // Reference STL from user's existing v0.2 prints: NOT an additional print.
  color([.50,.73,.96]) translate([0,0,y_plate_z+plate_t])
    import("../reference/servo_stand_v02_ALREADY_PRINTED.stl", convexity=4);
}

if(part=="full_layout") full_layout();
else if(part=="x_base") x_base();
else if(part=="x_carriage") x_carriage();
else if(part=="y_carriage") y_carriage();
else if(part=="x_runner") x_runner();
else if(part=="y_runner") y_runner();
else if(part=="x_rail_cap") x_rail_cap();
else if(part=="y_rail_cap") y_rail_cap();
else if(part=="servo_cassette") servo_cassette();
else if(part=="crank_disk") crank_disk();
else if(part=="pin_roller") pin_roller();
else if(part=="shim2") shim2();
else if(part=="shim4") shim4();
else if(part=="foot") foot();
else assembly();
