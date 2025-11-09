# Tractor Duty Cycle Simulator (MATLAB)

This repository contains a modular MATLAB implementation of a full-day tractor duty cycle.  
It stitches together **idle**, **transport**, and **field work** segments at 1 Hz resolution and computes:

- motion resistance forces/power  
- drawbar forces/power (ASABE-style draft model)  
- tractive efficiency, slip, and mobility number  
- PTO and engine power demand  
- colored plots by operating mode (idle / transport / field)  
- summary statistics of maximum power and speed per mode  

The code is structured so that **all physical and noise parameters are defined in the main file** (`main.m`).  
Helper functions (in separate `.m` files) only implement the math and stitching logic and should rarely need editing.

To run the simulation, provide your own on-road and off-road velocity profiles as .mat files. These profiles define the tractor’s speed patterns during transport and field-work segments.
