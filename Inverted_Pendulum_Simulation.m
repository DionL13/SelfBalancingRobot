%% Defining variables 
clc, close all

% Defining system parameters

m = 1;
M = 5;
g = 9.8; 
d = 0.5;
L = 2;
beta = 10;

% Defining initial conditions
y0 = [-15; 0; 0; 0];

%% Running simulation on uncontrolled system (u=0)

tspan = 0:0.01:30; % Defines array of time steps for every 0.01 seconds for 10 seconds
[t, yvals] = ode45(@(t,y) cartpend(y,m,M,g,d,L,beta,0),tspan, y0); % ode45 outputs time steps and yval at each time step 

%% Animating Simulation

skip = 10; % Adjusting number of frames run to speed up simulation
for i = 1:skip:size(yvals,1)
    draw_cartpend(t, yvals(i,:),m,M,g,L,d,beta,0) % Runs draw_cartpend on i-th row of yvals
end