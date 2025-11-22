function [t, yvals] = cart_accelerate(m,M,g,d,L,beta,K,y0,t_i,v_i,v_f,t0)
%{
Function takes in a target velocity v0 and accelerates the cart constantly to that speed
in time (2/3)*t0, then transitions to constant cart speed v0 in a time (1/3)*t0 to upright 
equilibrium. Cart will never need to accelerate indefinitely so will always require 
stabilization at a fixed velocity.
 
Note that t cannot be too small since this causes the
acceleration required to be too large, and since acceleration is
proportional to the leading angle, this breaks the linearisation for large
theta_0 values. 
%}

% Defining seperate time scales for each phase
a_t0 = (2/3)*t0; % acceleration time
t_t0 = (1/3)*t0; % transition time

% Defining required constants 
a = (v_f-v_i)/a_t0;
theta_0 = (M*(v_f-v_i))/((M+2*m)*g*a_t0); % Creates stable point at theta_0

% Defining time-varying variables
u_0 = @(t) beta*(v_i+a*t)+(M+m)*g*theta_0; 
x_ref  = @(t) [y0(1) + v_i*t+0.5*a*t^2; v_i+a*t; theta_0; 0]; 

% Simulating acceleration phase 
a_tspan = t_i:0.01:t_i+a_t0; % Defining acceleration simulation time as (2/3)*t0 seconds
[t_accel, yvals_accel] = ode45(@(t,y) cartpend(y,m,M,g,d,L,beta,u_0(t)-K*(y-x_ref(t))),a_tspan,y0); 

% Simulating transition to constant velocity 
[t_transition, yvals_transition] = cart_accel_transition(m,M,g,d,L,beta,K,yvals_accel(end,:),yvals_accel(end,3),0.01,t_accel(end),t_t0);
% 
% t = t_accel;
% yvals = yvals_accel;

t = [t_accel; t_transition];
yvals = [yvals_accel; yvals_transition];

end
