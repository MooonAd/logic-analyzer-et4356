//Copyright (C)2014-2025 Gowin Semiconductor Corporation.
//All rights reserved.
//File Title: Template file for instantiation
//Tool Version: V1.9.11.03 Education
//Part Number: GW1NR-LV9QN88PC6/I5
//Device: GW1NR-9
//Device Version: C
//Created Time: Fri Oct 23 10:13:09 2026

//Change the instance name and port connections to the signal names
//--------Copy here to design--------

    pll_50m your_instance_name(
        .clkout(clkout), //output clkout
        .lock(lock), //output lock
        .clkoutd3(clkoutd3), //output clkoutd3
        .reset(reset), //input reset
        .clkin(clkin) //input clkin
    );

//--------Copy end-------------------
