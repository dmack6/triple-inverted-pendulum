// ============================================================
//  Triple inverted pendulum — printed parts (parametric)
//  Render one part:  openscad -D 'part="link_top"' -o link_top.stl pendulum.scad
//  All dimensions in mm. Tune the fit values for your printer.
// ============================================================
part = "assembly_preview";
$fn = 72;

// ---------- fit / hardware ----------
brg_d      = 22.15;  // 608 bearing seat (press fit). Loosen to 22.3 if too tight
brg_w      = 7;      // 608 width
bolt_clear = 8.4;    // M8 clearance
head_af    = 13.3;   // M8 hex bolt head across flats (pocket)
nut_af     = 13.3;   // M8 nut across flats (magnet cap pocket)
rod_d      = 9.525;  // 3/8" hardwood dowel
rod_hole   = rod_d + 0.35;
m3         = 3.3;    // M3 clearance
m3_nut     = 5.7;    // M3 nut across flats
m5         = 5.3;
mag_d      = 6.25;   // AS5600 diametric magnet 6 x 2.5
mag_h      = 2.6;
pcb_w      = 23.6;   // AS5600 module board (measure yours!)
pcb_t      = 1.7;
wheel_span = 39.8;   // V-wheel centre distance across a 2020 rail (bottom holes are slotted ±2)

// ---------- joint geometry ----------
hub_d = 26;  hub_t = 14;       // link top hub
hs_d  = 32;  hs_t  = 15;       // bearing housing (2 x 608 + 1 mm centre lip)
enc_gap = 14.5;                // housing face -> encoder PCB face (~1.5 mm air gap chip-to-magnet)
head_pocket = 2.5;             // bolt head pocket depth: makes M8x35 end flush with the nut

module hexp(af,h){ cylinder(d=af/cos(30), h=h, $fn=6); }

module bearing_bore(){
    translate([0,0,-1]) cylinder(d=18, h=hs_t+2);
    translate([0,0,-0.01]) cylinder(d=brg_d, h=brg_w);
    translate([0,0,hs_t-brg_w]) cylinder(d=brg_d, h=brg_w+0.01);
}
module cross_pin(x, zc){          // M3 pin through the dowel, nut trap underneath
    translate([x,0,-1]) cylinder(d=m3, h=40);
    translate([x,0,-0.01]) hexp(m3_nut, 2.6);
}

// Link top: hex-bolt hub + dowel socket (socket bottom 16 mm from joint axis)
module link_top(){
    difference(){
        union(){
            cylinder(d=hub_d, h=hub_t);
            translate([-46,-8,0]) cube([46-9, 16, hub_t]);
        }
        translate([0,0,-1]) cylinder(d=bolt_clear, h=hub_t+2);
        translate([0,0,hub_t-head_pocket]) hexp(head_af, 6);  // bolt head pocket (locks bolt to link)
        translate([-47,0,hub_t/2]) rotate([0,90,0]) cylinder(d=rod_hole, h=47-16);
        cross_pin(-32, hub_t/2);
    }
}

// Link bottom: bearing housing + encoder ears + dowel socket (socket bottom 20 mm from axis)
module link_bottom(){
    difference(){
        union(){
            cylinder(d=hs_d, h=hs_t);
            for(s=[-1,1]) translate([-5, s>0 ? 12 : -27, 0]) cube([10,15,5]);
            translate([12,-8,0.5]) cube([50-12, 16, 14]);
        }
        bearing_bore();
        for(s=[-1,1]) translate([0,s*22,-1]) cylinder(d=m3, h=8);
        translate([20,0,7.5]) rotate([0,90,0]) cylinder(d=rod_hole, h=31);
        cross_pin(36, 7.5);
    }
}

// Tip end: dowel socket + pocket for optional tip mass (stacked M8 washers/nuts)
module tip_end(){
    difference(){
        union(){
            cylinder(d=30, h=18);
            translate([10,-8,2]) cube([40,16,14]);
        }
        translate([0,0,3]) cylinder(d=17.6, h=16);
        translate([10,0,9]) rotate([0,90,0]) cylinder(d=rod_hole, h=41);
        cross_pin(34, 9);
    }
}

// Encoder bridge: bolts to the housing ears, holds the AS5600 board facing the magnet
module encoder_mount(){
    difference(){
        union(){
            translate([-14,-27,0]) cube([28,54,3]);
            for(s=[-1,1]) translate([-5, s*22-5, 0]) cube([10,10,3+enc_gap]);   // legs: board face ends up enc_gap from housing
        }
        translate([-pcb_w/2,-pcb_w/2,3-pcb_t+0.01]) cube([pcb_w,pcb_w,pcb_t+5]);   // board pocket
        for(s=[-1,1]) translate([0,s*22,-1]) cylinder(d=m3, h=30);
        for(s=[-1,1]) translate([0,s*22,-0.01]) hexp(m3_nut, 2.6);
        translate([-15,-4,-1]) cube([8,8,10]);                                       // wire exit
        translate([-2,-8,-1]) cube([4,16,10]);                                      // zip-tie / glue slot
    }
}

// Magnet cap: pushes onto the M8 nut, holds the diametric magnet on the joint axis
module magnet_cap(){
    difference(){
        cylinder(d=18, h=10);
        translate([0,0,-0.01]) hexp(nut_af, 6);          // sits on the nut, rim clears the bearing seal
        translate([0,0,5.9]) cylinder(d=9, h=0.9);        // relief for bolt end
        translate([0,0,10-mag_h]) cylinder(d=mag_d, h=mag_h+1);
    }
}

// Inner-race shim (3 per joint) and joint-2 spacer
module race_shim(){ difference(){ cylinder(d=11.5,h=1); translate([0,0,-1]) cylinder(d=bolt_clear,h=3);} }
module spacer_j2(){ difference(){ cylinder(d=11.5,h=21.5); translate([0,0,-1]) cylinder(d=bolt_clear,h=24);} }  // joint 2 only, use M8x55

// Pivot block: bolts to the cart plate; joint-1 housing 25 mm out, encoder 1 on a pedestal behind it
module pivot_block(){
    difference(){
        union(){
            translate([-31,-30,0]) cube([62,60,5]);                         // flange
            for(s=[-1,1]) translate([s>0 ? 19 : -31,-15,0]) cube([12,30,40]); // side walls
            translate([-31,-16,25]) cube([62,32,15]);                       // housing bridge
            translate([0,0,25]) cylinder(d=hs_d, h=hs_t);
            translate([-15,-15,0]) cube([30,30,25-enc_gap]);                // encoder pedestal
        }
        translate([0,0,25]) bearing_bore();
        translate([-pcb_w/2,-pcb_w/2,25-enc_gap-pcb_t]) cube([pcb_w,pcb_w,pcb_t+1]);
        translate([-4,-20,5]) cube([8,40,4]);                               // wire channel
        for(x=[-25,25], y=[-24,24]) translate([x,y,-1]) cylinder(d=m3, h=10);
    }
}

// Cart plate: rides on 4 V-wheels on the rail's front face; belt clamps at the top corners
module belt_jaw(){  // lower jaw with GT2 ridges; belt runs along x
    difference(){
        union(){
            translate([-7.5,26,6]) cube([15,7.3,10]);
            for(i=[-3:3]) translate([i*2-0.5,33.3,6]) cube([1,0.75,10]);
        }
        for(dx=[-4.5,4.5]) { translate([dx,20,11]) rotate([-90,0,0]) cylinder(d=m3,h=20);
                             translate([dx,25.99,11]) rotate([-90,0,0]) hexp(m3_nut,2.6); }
    }
}
module cart_plate(){
    difference(){
        union(){
            translate([-55,-40,0]) cube([110,80,6]);
            for(x=[-42,42]){
                translate([x, wheel_span/2,-5.9]) cylinder(d=8.5,h=5.91);
                hull() for(dy=[-2,2]) translate([x,-wheel_span/2+dy,-5.9]) cylinder(d=8.5,h=5.91);
            }
            for(s=[-1,1]) translate([s*47.5,0,0]) belt_jaw();
        }
        for(x=[-42,42]){
            translate([x, wheel_span/2,-7]) cylinder(d=m5,h=20);
            hull() for(dy=[-2,2]) translate([x,-wheel_span/2+dy,-7]) cylinder(d=m5,h=20);
            // 3 mm counterbores so M5x25 screws reach fully through the nylock nuts
            translate([x, wheel_span/2,3]) cylinder(d=9.5,h=4);
            hull() for(dy=[-2,2]) translate([x,-wheel_span/2+dy,3]) cylinder(d=9.5,h=4);
        }
        for(x=[-25,25], y=[-24,24]){ translate([x,y,-1]) cylinder(d=m3,h=10);
                                     translate([x,y,-0.01]) hexp(m3_nut,2.6); }
        translate([-6,-38,-1]) cube([12,8,10]);                             // cable slot
    }
}
module belt_cap(){
    difference(){ translate([-7.5,0,0]) cube([15,10,5]);
        for(dx=[-4.5,4.5]) translate([dx,5,-1]) cylinder(d=m3,h=7); }
}

// End mount: slides over the rail end, stands on the table, carries the motor (or idler)
module end_mount(motor=true){
    cy = 34 + 6.37;                 // pulley centre height (belt strand at y=34)
    difference(){
        union(){
            translate([-30,-15,-25]) cube([30,30,30]);                     // sleeve
            translate([-30,-52,0]) cube([78,115,5]);                       // front plate
            translate([-30,-52,-80]) cube([78,6,85]);                      // foot (sits on table)
            translate([-30,-46,-25]) cube([30,31,30]);                     // web
        }
        translate([-31,-10.2,-20.2]) cube([32,20.4,20.4]);                 // rail
        for(x=[-9,-21]) { translate([x,8,-10]) rotate([-90,0,0]) cylinder(d=m3,h=20);
                          translate([x,12.5,-10]) rotate([-90,0,0]) hexp(m3_nut,3); }
        translate([-24,-45,-60]) cube([18,6,40]);                          // lighten web
        if(motor){
            translate([24,cy,-1]) cylinder(d=23,h=8);
            for(dx=[-15.5,15.5], dy=[-15.5,15.5]) translate([24+dx,cy+dy,-1]) cylinder(d=m3,h=8);
        } else {
            hull() for(dx=[-4,4]) translate([24+dx,cy,-1]) cylinder(d=m5,h=8);
        }
        for(x=[-15,33]) translate([x,-60,-40]) rotate([-90,0,0]) cylinder(d=4.5,h=20); // table screws
        translate([-8,-30,-1]) cube([16,10,8]);                             // switch zip-tie slot
    }
}
module idler_spacer(){ difference(){ cylinder(d=9,h=1.5); translate([0,0,-1]) cylinder(d=m5,h=4);} }

// ---------- assembly preview (for checking) ----------
module preview(){
    color("silver") translate([-500,-10,-20]) cube([1000,20,20]);
    color("orange") translate([0,0,1]) cart_plate();
    color("gold") translate([0,0,7]) pivot_block();
    color("tomato") translate([0,-250,48]) rotate([0,0,90]) translate([0,0,0]) link_bottom();
    color("steelblue") translate([500,0,0]) end_mount(true);
    color("steelblue") translate([-500,0,0]) mirror([1,0,0]) end_mount(false);
}

if (part=="link_top")      link_top();
if (part=="link_bottom")   link_bottom();
if (part=="tip_end")       tip_end();
if (part=="encoder_mount") encoder_mount();
if (part=="magnet_cap")    magnet_cap();
if (part=="race_shim")     race_shim();
if (part=="spacer_j2")     spacer_j2();
if (part=="pivot_block")   pivot_block();
if (part=="cart_plate")    cart_plate();
if (part=="belt_cap")      belt_cap();
if (part=="motor_mount")   end_mount(true);
if (part=="idler_mount")   mirror([1,0,0]) end_mount(false);
if (part=="idler_spacer")  idler_spacer();
if (part=="assembly_preview") preview();
