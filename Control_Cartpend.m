%% Defining variables required for control

clc, close all
s = 1; % Pole placement variable, s=1 upgright, s=-1 down

A = [0 1 0 0;
     0 -beta/M m*g/M 0;
     0 0 0 1;
     0 beta*s/(M*L) (M+m)*g*s/(M*L) 0];

B = [0; 1/M; 0; -s/(M*L)];

% Placing all eigenvalues into stable region
eigs = [0; -2.1; -2.2; -2.3]; % position eigenvalue 0 since x is a free variable
K = place(A,B,eigs); % Calculating feedback matrix which produces desired eigenvalues

%% Simulating controlled pendulum in natural upright equilibrium

tspan = 0:0.01:10; 
[t, yvals] = ode45(@(t,y) cartpend(y,m,M,g,d,L,beta,-K*(y-[4; 0 ; 0; 0])),tspan,y0); % Finding stable equilibrium at x=4

%% Simulating motion at an angle theta_0

% Defining parameters required for movement 
theta_0 = pi/6; % Defining desired angle
a = ((M+2*m)*g*theta_0)/M;
u_0 = @(t) beta*a*t+(M+m)*g*theta_0; % Defining u_0(t) 
x_ref  = @(t) [0.5*a*t^2; a*t ; theta_0; 0]; % Defining reference state x_ref(t)

tspan = 0:0.01:10; 
[t, yvals] = ode45(@(t,y) cartpend(y,m,M,g,d,L,beta,u_0(t)-K*(y - x_ref(t))),tspan, y0); % Plotting non-autonomous system

%% Simulating acceleration (3 secs) to constant velocity (3 secs), then deceleration (3 secs) to stationary
clc

% Simulating acceleration phase
[t1, yvals1] = cart_accelerate(m,M,g,d,L,beta,K,y0,0,0,5,3);
% yvals1

% Simulating constant velocity 
[t2, yvals2] = cart_constant(m,M,g,d,L,beta,K,yvals1(end,:),t1(end),yvals1(end,2),3); % Starts from last state of previous phase
yvals2(end,:)

% Simulating deceleration phase 
[t3, yvals3] = cart_accelerate(m,M,g,d,L,beta,K,yvals2(end,:),t2(end),yvals2(end,2),0,15);

t = [t1;t2;t3]; % Defining total time 
yvals = [yvals1; yvals2; yvals3]; % Defining yvals piecewise as the concatenation of three phases, retaining row structure of yvals

%% Animating Simulation

figure(1)
skip = 10; % Adjusting number of frames run to speed up simulation
for i = 1:skip:size(yvals,1)
    draw_cartpend(t, yvals(i,:),m,M,g,L,d,beta,0) % Runs draw_cartpend on i-th row of yvals
end

figure(2)
plot(t,yvals(:,2)) % NEEDS FIXING: WORK OUT WHAT THE BUMPS ARE AND MAKE VELOCITY PROFILE SMOOTH TO AVOID LARGE DISTURBANCES TO STABILITY

