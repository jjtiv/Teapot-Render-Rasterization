Jonas Tividor
CMSC435
Mon/Wed 1:00-2:15pm
Project 3 - Rasterization

IMPORTANT NOTICES:
I own a windows machine and had a lot of trouble getting Eigen to set up. So my include path uses the entire enclude path on my machine.
THIS WILL NOT WORK ON OTHER MACHINES.
You might need to replace the #include <C:/Toolbox/Eigen/...> to just Eigen/Dense in order to run my code.


To Run program:
Type "make" and an executable should be created
To run this executable just type "./rasterize {input} {output}"

This program takes in an nff file and generates polygons and implements the graphics rendering pipline to calculate the colors of pixels on the screen.
Processes such as vertex processing, rasterization, fragment processing are implemented. Shading methods on are also implemented to allow for shadng.

Resources Used:
Bargteil Lectures
Eigen Library Look-up

For issues with compiling or running contact @
jonast1@umbc.edu