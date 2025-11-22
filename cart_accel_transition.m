function [t, yvals] = cart_accel_transition(m,M,g,d,L,beta,K,y0,theta_i,theta_f,t_i,t0)
%{
Function accelerates the cart from an initial theta value theta_i to 
a final value theta_f from an initial time t_i to a final time t0, then sets the acceleration to what it
needs to be to hold the final theta value. Allows for smooth transitions
between movement types (e.g. constant speed, acceleration/deceleration).
u_0(t) describes the control required to maintain the reference state.
%}

% Defining variable for sign of angular velocity (depending on direction of
% transition
if theta_i > theta_f
    sgn = 1;
elseif theta_i < theta_f
    sgn = -1;
end 

% Initialising angular velocity parameters
[c_1, c_2] = find_cs(t0,theta_f,theta_i, sgn); % NEEDS FIXING, NOT CORRECT fzero 
% INITIAL VALUE FOR NEGATIVE theta_i

% Defining desired angular velocity behaviour
omega_t = @(t) -sgn*c_1.*t.^2.*exp(-c_2.*t);
omega_dot_t = @(t) sgn*c_1.*t.*exp(-c_2.*t).*(c_2.*t-2);
theta_t = @(t) sgn*(c_1/c_2^3).*exp(-c_2.*t).*(c_2^2.*t+2*c_2.*t+2);

% Initialising state variables 
[x_t, v_t, a_t] = numerical_v_x(c_1,c_2,y0,t_i,t0,g,L,theta_t); % ~8th order saturation point

% Defining reference state
x_ref = @(t) [x_t(t); v_t(t); theta_t(t); omega_t(t)];

% Defining control u_0(t)
u_0 = @(t) (M+m).*a_t(t) + m.*L.*omega_dot_t(t).*cos(theta_t(t)) - m.*L.*(omega_t(t)).^2.*sin(theta_t(t));

% Simulating transition 

tspan = t_i:0.01:t_i+t0; % Defining simulation time length starting from t_i
options = odeset('RelTol',1e-4,'AbsTol',1e-6); % Defines less strict integration
[t, yvals] = ode45(@(t,y) cartpend(y,m,M,g,d,L,beta,u_0(t)-K*(y - x_ref(t))),tspan,y0, options); 
end 



function [x_t, v_t, a_t] = numerical_v_x(c_1,c_2,y0,t_i,t0,g,L,theta_t)
%{
Function integrates a(t) numerically using trapezoidal approximation over N points due to having no analytical integral.
This then produces a set of points for v(t) from t_i to t_i+t0, which is
then interpolated to an n-th order polynomial to approximate v(t) over the
relevant time domain. This polynomial is then integrated to give the
approximate position x(t). 
%}

a_t = @(t) (g.*sin(theta_t(t)) - L.*c_1.*t.*exp(-c_2.*t).*(c_2.*t-2))./(cos(theta_t(t)));

% Defining integral over initial time to final time, N points 
tspan = t_i:0.01:t_i+t0;
a_vals = a_t(tspan);

% Performing trapezoidal integral approximation to obtain set of velocity
% and position points
v_vals = y0(2) + cumtrapz(tspan, a_vals);
x_vals = y0(1) + cumtrapz(tspan, v_vals);

% Defining functions with inputs t and outputs v_t, x_t as interpolated
% polynomials
v_t = @(t) interp1(tspan, v_vals, t, 'pchip');
x_t = @(t) interp1(tspan, x_vals, t, 'pchip');
a_t = @(t) interp1(tspan, a_vals, t, 'pchip'); % Redefining acceleration as a polynomial to reduce run time
 
end 

    
function [c_1, c_2] = find_cs(t0, theta_err, theta_i, sgn)
%{
Calculates c_1 and c_2 which satisfy conditions for acceleration transition
%}

c2_eqn = @(c2) exp(c2*t0)/(sgn*(1/theta_err)*(c2^2*t0^2 + 2*c2*t0+2)) - theta_i/2; % Eqn to numerically solve for c2
c_2 = fzero(c2_eqn, 2); % % Searching for root by seeing when function crosses zero point. Close to 2 (from plot in check.m)
c_1 = (c_2^3*exp(c_2*t0))/(sgn*(1/theta_err)*(c_2^2*t0^2+2*c_2*t0+2));
end 



%% Attempted Analytical Integration (UNUSED)


function [x_t,v_t,a_t,theta_t] = symbolic_to_numeric(c_1,c_2,g,L)
% NEEDS FIXING: Integrate a(t) numerically from t_i to t_i +step to get
% v(ti+step)-v(t_i), then repeat iteratively to get v(t) profile over t_i
% to t_i+t0 since this is the region over which we care about v(t). Then
% fit a n-th order polynomial to it as an approximation by interpolating
% between points for v(t), and save this function as the used function for
% v(t). x(t) is then the direct integral of this approximation.


%{
Defining symbolic functions to later redine as function handles, required
for a_t and theta_t since are involved with integrals which need symbolic
functions
%}

syms t_sym 
theta_t_sym = (c_1/c_2^3)*exp(-c_2*t_sym)*(c_2^2*t_sym+2*c_2*t_sym+2);
a_t_sym = (g*sin(theta_t_sym) - L*c_1*t_sym*exp(-c_2*t_sym)*(c_2*t_sym-2))/(cos(theta_t_sym));

v_t_sym = int(a_t_sym,t_sym); 
x_t_sym = int(v_t_sym,t_sym);

% Defining functions as function handles post-integration

theta_t = matlabFunction(theta_t_sym);
a_t = matlabFunction(a_t_sym);

v_t = matlabFunction(v_t_sym);
x_t = matlabFunction(x_t_sym);
end 

