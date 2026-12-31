function p = snake_params()
%SNAKE_PARAMS  A snake arm that is pushed through a port: 18 links, each joint bends in two directions. SI units.
p.n = 18; p.L = 0.07; p.radius = 0.02; p.bend = deg2rad(38);                                   % links, length, body radius, largest bend of one joint
p.Rmin = 0.135; p.step = 0.04; p.margin = 0.01;                                                 % tightest curve planned, length of a path piece, safety distance
p.fov = deg2rad(100); p.rays = 41; p.range = 0.6; p.noise = 0.004; p.ring = 0.08;                                      % depth camera in the head; ring of short-range sensors around it
p.m = 0.14; p.Ixx = p.m*p.radius^2/2; p.Iyy = p.m*(p.L^2/12+p.radius^2/4); p.mtip = 0.08; p.g = 9.81;             % link mass, camera mass
p.taumax = 25; p.fric = 0.15; p.visc = 0.05; p.rotor = 0.05; p.speed = 0.05; p.qdmax = 1.0; p.base = [-1.40 0 0];                              % drive limit Nm, joint friction, motor inertia seen at the joint through the gear, tip speed m/s; carriage start
end
