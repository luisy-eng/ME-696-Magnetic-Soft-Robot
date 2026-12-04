/* ME696 XY Lite v0.4 | integrated guide rails and direct servo mounts
   Prototype geometry; NOT fit tested, do not power before checking full travel.
   mm units; 2x DS3245SG positional servos; original INJORA stand reused.
   Components: x_base, x_carriage, y_carriage, crank_adapter (print 2).
   OPTIONAL: foot (print 4) if no rigid nonmagnetic 53+mm base spacers.
   Default preview: full_with_stand, use part="..." to export individual STLs.
   The captured lips slope at 45 degrees. Carriages insert from open rail ENDS.
   Optional commercial M3 hardware provides metal drive pin: no plastic pin.
*/
$fn=48;
part="full_with_stand";
explode=0;

// Coordinates measured from center; plate envelopes inherited from v0.3.
BX=220; BY=198; BT=6;
XCX=182; XCY=172; XT=6;
YCX=138; YCY=146; YT=6;
fit=0.9;              // edge-to-wall PETG clearance (each side)
wall=10; lip=3.4; lip_rise=3.4;
support_h=14;        // servo horn clearance (not experimentally validated)
washer_gap=0.9;      // vertical gap between slider surface and 45-degree lip
x_sheet_z=BT+support_h;       // 20
x_y_sheet_z=x_sheet_z+XT+support_h; // 40
x_servo=[-65,-40];
y_servo=[0,40];
crank_r=12;
slot_len=40;
slot_width=6.4;     // 3mm smooth pin and clearance; test before spinning

module centered_slot(tot,d) {hull(){translate([-(tot-d)/2,0]) circle(d=d);translate([(tot-d)/2,0]) circle(d=d);}}
module slot_cut(x,y,z,tot,d,h,theta=0){translate([x,y,z])rotate([0,0,theta])linear_extrude(height=h)centered_slot(tot,d);}

// Can a DS3245SG body + mounting ears fit? Existing measurements are nominal.
// Reference shaft center is offset 10mm toward the left of the body.
module motor_through_pattern(cx,cy,z,h){
  translate([cx+9.8,cy,z]) cube([42.6,23.0,h],center=true);
  for(dx=[-17.5,37.5],dy=[-5,5])
    slot_cut(cx+dx,cy+dy,z-h/2-.1,6.7,3.5,h+.2,0);
}
// 4 slots from existing v0.2 INJORA servo stand, actual x +/-46; y -23 and +46.
module stand_slots(z,h){for(x=[-46,46],y=[-23,46])slot_cut(x,y,z,13,4.5,h,0);}

// Cantilevered 45-degree anti-lift lip integrated into rail; made by linear extrusion
// of a trapezoid along motion axis. Print with lip extending upward + inward.
module guide_along_x(s,inner_y,length,z_start,z_lip_start){
  // Positive y uses the y+ wall; negative y uses a mirrored section.
  translate([-length/2,0,0]) rotate([90,0,90])
    linear_extrude(height=length)
      polygon(points=[
        [s*inner_y,z_start],
        [s*(inner_y+wall),z_start],
        [s*(inner_y+wall),z_lip_start+lip_rise],
        [s*(inner_y-lip),z_lip_start+lip_rise],
        [s*inner_y,z_lip_start]
      ]);
}
// For y-direction rails, rotate x rail concept in XY plane.
module guide_along_y(s,inner_x,length,z_start,z_lip_start){
  rotate([0,0,90]) guide_along_x(-s,inner_x,length,z_start,z_lip_start);
}
// Motor under the base; Y motor travels with X carriage through extra base opening.
module x_base(){
  difference(){
    union(){
      translate([-BX/2,-BY/2,0])cube([BX,BY,BT]);
      // Integrated flat X runner tracks; wide printed support below X carriage.
      for(yy=[-75,75])translate([-105,yy-5,BT])cube([210,10,support_h]);
      // Integrated captured guide lips: upper surfaces above the X plate.
      for(s=[-1,1])guide_along_x(s,XCY/2+fit,BX,BT,x_sheet_z+XT+washer_gap);
    }
    // DS motor shell and ears, unobstructed through the bottom plate.
    motor_through_pattern(x_servo[0],x_servo[1],BT/2,BT+.2);
    // Clearance for traveling Y servo body through whole planned X stroke.
    translate([-50,17,-.1])cube([105,48,BT+.2]);
    // Optional foot mounting M4 through holes.
    for(x=[-98,98],y=[-87,87])translate([x,y,-.1])cylinder(d=4.5,h=BT+.2);
  }
}
module x_carriage(){
  difference(){
    union(){
      translate([-XCX/2,-XCY/2,0])cube([XCX,XCY,XT]);
      // Integrated supports under the Y carriage; parallel to Y motion.
      for(xx=[-56,56])translate([xx-5,-80,XT])cube([10,160,support_h]);
      // Y movement guide/anti-lift lips (insert Y plate from a Y rail end).
      for(s=[-1,1])guide_along_y(s,YCX/2+fit,164,XT,XT+support_h+YT+washer_gap);
    }
    // X servo's transverse yoke slot along Y.
    slot_cut(x_servo[0],x_servo[1],-.1,slot_len,slot_width,XT+.2,90);
    // Servo Y mounts directly to moving X carriage with steel screws & washers.
    motor_through_pattern(y_servo[0],y_servo[1],XT/2,XT+.2);
  }
}
module y_carriage(){
  difference(){
    union(){
      translate([-YCX/2,-YCY/2,0])cube([YCX,YCY,YT]);
      // Built-in mounting risers beneath stand base prevent interference
      // between stand footprint and Y drive slot/pin, without extra printed parts.
      for(x=[-46,46],y=[-23,46])
        translate([x,y,YT]) cylinder(d=20,h=8);
    }
    // Y servo's transverse yoke slot along X.
    slot_cut(y_servo[0],y_servo[1],-.1,slot_len,slot_width,YT+.2,0);
    // Stand bolts go through risers and y plate; match v0.2 stand pattern.
    stand_slots(-.1,YT+8+.2);
  }
}
module crank_adapter(){
  // 25T stock servo horn must be used; this disk bolts to its stock horn,
  // NOT directly onto servo splines. Horn holes not measured.
  difference(){
    cylinder(d=36,h=5);
    translate([0,0,-.1])cylinder(d=6,h=5.2);
    // four adjustable radial slots to find two symmetric horn screw locations
    for(a=[45,135,225,315])
      rotate([0,0,a]) translate([9.5,0,-.1])
        linear_extrude(height=5.2)centered_slot(9,3.0);
    translate([crank_r,0,-.1])cylinder(d=3.4,h=5.2);
  }
}
module foot(){
  difference(){
    union(){cylinder(d=23,h=53);cylinder(d=27,h=5);}
    translate([0,0,-.1])cylinder(d=4.5,h=53.2);
    translate([0,0,49])cylinder(d=8.5,h=4.2);
  }
}

// OPTIONAL: mini guides for a 10-minute slide-clearance preflight before large plates.
// Print BOTH to test the same XY clearance and 45-degree anti-lift geometry.
module guide_fit_base(){
  difference(){
    union(){
      translate([-30,-29,0])cube([60,58,BT]);
      for(yy=[-10,10])translate([-26,yy-3,BT])cube([52,6,support_h]);
      for(side=[-1,1])guide_along_x(side,15+fit,60,BT,BT+support_h+6+washer_gap);
    }
  }
}
module guide_fit_slider(){translate([-23,-15,0])cube([46,30,6]);}
// OPTIONAL: hole and shell fit tester for one DS3245SG, before long prints.
module motor_fit_coupon(){
  difference(){
    translate([-30,-23,0])cube([85,46,BT]);
    motor_through_pattern(0,0,BT/2,BT+.2);
  }
}

module assembly(){
  color([.25,.53,.76]) x_base();
  color([.81,.85,.88]) translate([0,0,x_sheet_z+explode]) x_carriage();
  color([.93,.74,.27]) translate([0,0,x_y_sheet_z+2*explode]) y_carriage();
  // Servo locations only; inserts must be checked physically.
  // Optional feet are visualized only in this assembly, not required to print
  // if equivalent rigid supports are available.
  for(x=[-98,98],y=[-87,87])color([.57,.59,.65])
    translate([x,y,-53])foot();
}
module full_with_stand(){
  assembly();
  color([.58,.77,.97])translate([0,0,x_y_sheet_z+2*explode+YT+8])
     import("../reference/servo_stand_v02_ALREADY_PRINTED.stl",convexity=5);
}
if(part=="guide_fit_base")guide_fit_base();
else if(part=="guide_fit_slider")guide_fit_slider();
else if(part=="motor_fit_coupon")motor_fit_coupon();
else if(part=="x_base")x_base();
else if(part=="x_carriage")x_carriage();
else if(part=="y_carriage")y_carriage();
else if(part=="crank_adapter")crank_adapter();
else if(part=="foot")foot();
else if(part=="assembly")assembly();
else full_with_stand();
