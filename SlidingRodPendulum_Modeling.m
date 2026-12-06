%% ELEC 481 - Sliding Rod Inverted Pendulum
clc;clear;close all;
s=tf('s');
%% Part I - Classical Control
%% List of fixed physical parameters
l_o = 0.330;        %Length of pendulum rod from pivot to the sliding rod T section
m_1o = 0.103;       %Mass of the sliding rod with belt, belt clamps, and rubber end guards
m_w1 = 0.110;       %This is set to zero since "donut" weights aren't used
m_w2 = 1.000;       %Mass of brass balance weight
m_2o = 0.785 ;      %Mass of the complete moving assembly minus m1 and m_w2
l_co = 0.0711;      %Position of cg of the complete pendulum with the sliding rod and balance weight removed
J_star_o = 0.0246;  %Inertia evaluated when m_w2 = 0;
l_w2 = -0.1084;      %Signed distance from pivot to c.g of balance mass
g = 9.807;
k_f = 0.0013;       %Combined DAC-amplifier-motor-pulley gain
k_x = 50200;        %Sliding rod encoder
k_a = 2546;         %Pendulum angle encoder
k_s = 32;           %DSP controller firmware scale factor
%% List of derived physical parameters
m_1 = m_1o+m_w1;    %Mass of complete sliding rod including all attached elements
m_2 = m_2o+m_w2;    %Mass of the complete assembly minus m1
l_c = (m_w2*l_w2+m_2o*l_co)/(m_2);
J_oe = J_star_o + m_1*l_o^2 + m_w2*l_w2^2;
J_star = J_oe-m_1*l_o^2;
%% PD Control of the Sliding Rod
m_2_star = J_star/(l_o^2);
m_star = (m_1*m_2_star)/(m_1+m_2_star);
k_hw = k_x*k_s*k_f;
zeta = 1;
wn = 63;
kd = 2*zeta*wn*m_star/k_hw;
kp = m_star*wn^2/k_hw;
C = kp+kd*s;
num_g1 = k_hw;
den_g1 = [m_star 0 0];
G1 = tf(num_g1,den_g1);
% figure;
% rlocus(C*G1);
% format long g;
% fprintf('The value of the Kp gain is:  ');
% disp(kp);
% fprintf('The value of the Kd gain is: ');
% disp(kd);
%% Outer Loop for theta(s)/x(s)
k_star = (k_a*m_1*l_o)/(k_x*J_oe);
% 1. Numerical Model for Control System Toolbox
num_g2 = [-1 0 g/l_o];
den_g2 = [1 0 -(m_1*l_o+m_2*l_c)*g/J_oe];
G2 = k_star * tf(num_g2, den_g2);
syms r_1 r_0 s_1 s_0 s_sym;
num_g2_sym = -s_sym^2 + g/l_o;
den_g2_sym = s_sym^2 - (m_1*l_o + m_2*l_c)*g/J_oe;
R_s = r_1*s_sym + r_0;
S_s = s_1*s_sym + s_0;
%Current characteristic polynomial
D_cl = expand(den_g2_sym*R_s + k_star*num_g2_sym*S_s);
% disp(D_cl);
%Desired characteristic polynomial
D_cl_desired = expand((s_sym+pi+pi*1i)*(s_sym+pi-pi*1i)*(s_sym+3*pi));
% disp(D_cl_desired);
% Extract ALL coefficients, including s^3
coeffs_cl = coeffs(D_cl, s_sym, 'All');
coeffs_des = coeffs(D_cl_desired, s_sym, 'All');
% Match all four coefficients
eqns = coeffs_cl == coeffs_des;
% Solve for the four unknowns
sol = solve(eqns, [r_1, r_0, s_1, s_0]);
% fprintf('r1_val:');
r_1_val = double(sol.r_1);
% disp(r_1_val);
% fprintf('r0_val:');
r_0_val = double(sol.r_0);
% disp(r_0_val);
% fprintf('s1_val');
s_1_val = double(sol.s_1);
% disp(s_1_val);
% fprintf('s0_val');
s_0_val = double(sol.s_0);

% Numerical validation
s = tf('s');
R_num = r_1_val*s + r_0_val;
S_num = s_1_val*s + s_0_val;
G2_num = k_star*tf(num_g2,den_g2);
T_cl = feedback(G2_num*S_num/R_num,1);
% disp('Actual closed-loop poles:')
% disp(pole(T_cl))
% disp('Desired closed-loop poles:')
% disp([-pi+1i*pi; -pi-1i*pi; -3*pi])

% Prefilter gain
G2_dc = dcgain(G2_num);

R0 = dcgain(R_num);
S0 = dcgain(S_num);

k_pfc = S0+R0/G2_dc;
% fprintf('The prefilter gain =%.6f\n',k_pfc);
disp('All Classical Controllers are tuned');
sim("ECP_InvertedPendulum.slx",20);

%% Plotting the response
% figure;
% plot(t,theta_ref,'-r');
% hold on;
% plot(t,theta_out,'-b');
% hold off;
% title('Reference & Plant Response');
% xlabel('Time (s)');
% ylabel('Amplitude (\circ)')
% legend('theta_{ref}','theta_{out}');
% 
% KA = 2546; %counts / rad
% desired_angle = 0.174533;
% input_angle_count = desired_angle;

%% Part II - Modern Control

%% Full State Feedback

A = [0      1       0       0;
    m_2*l_c*g/J_star        0       m_1*g/J_star        0;
    0       0       0       1;
    (J_star-m_2*l_o*l_c)*g/J_star       0       -m_1*l_o*g/J_star       0];
B = 1/J_star*[0;-l_o;0;J_oe/m_1];
C_ideal = eye(4);
C_real = [1 0 0 0;
     0 0 1 0];
D_ideal = [0;0;0;0];
D_real = [0;0];
% Desired Transient Response Characteristics
desired_theta = 10; %Desired reference signal amplitude
OS = 2;
zeta = -log(OS/100)/(sqrt(pi^2+(log(OS/100))^2));
ts = 3;
wn = 4/(zeta*ts);
p1 = -zeta*wn+1i*wn*sqrt(1-zeta^2);
p2 = conj(p1);
p3 = -5*zeta*wn;
p4 = -6*zeta*wn;

p_des = [p1 p2 p3 p4];
K = -place(A,B,p_des);
%Closed Loop SS
Acl = A+B*K;
% Reference precompensator
C_theta = [1 0 0 0];
Nbar = -1/(C_theta*(Acl^-1*B));
% Running the simulation
% sim("StateFeedbackSlidingRod.slx",10);

% theta = data(:,1);
% x_measured = data(:,2);

% figure;
% plot(t,rad2deg(theta),'-r','LineWidth',0.8);
% xlabel('Time (s)');
% ylabel('\theta(t)');
% title('Full-State Feedback - Pole Placement Controller');

% info = stepinfo(theta,t);
% OS = info.Overshoot;
% Ts = info.SettlingTime;
% fprintf('OS %: ');
% disp(OS);
% fprintf('Settling time: ');
% disp(Ts);

%% Full Order observer

p_obs = [-5 -5.5 -6 -6.5];
L = -place(A',C_real',p_obs)';
A_o = A+L*C_real;
B_o = [B+L*D_real -L];
C_o = eye(4);
C_theta_hat = [1 0 0 0];
D_theta_hat = zeros(1,3);
D_o = zeros(4,3);
C_controller = K;
D_controller = zeros(1,3);

%% Full-Order Observer - State Estimation Comparison
% sim("FullOrderObserverFeedbackSlidingRod.slx",100);
% % Actual states
% theta     = rad2deg(data(:,1));
% theta_dot = rad2deg(data(:,2));
% x         = data(:,3);
% x_dot     = data(:,4);
% 
% % Estimated states
% theta_hat     = rad2deg(data_estimates(:,1));
% theta_dot_hat = rad2deg(data_estimates(:,2));
% x_hat         = data_estimates(:,3);
% x_dot_hat     = data_estimates(:,4);
% 
% figure('Color','w');
% 
% % Angular position
% subplot(2,2,1);
% plot(t,theta,'-b','LineWidth',1.2);
% hold on;
% plot(t,theta_hat,'--r','LineWidth',1.2);
% xlabel('Time (s)');
% ylabel('$\theta$ (deg)','Interpreter','latex');
% title('Angular Position');
% legend('Actual','Estimated','Location','best');
% grid on;
% 
% % Angular velocity
% subplot(2,2,2);
% plot(t,theta_dot,'-b','LineWidth',1.2);
% hold on;
% plot(t,theta_dot_hat,'--r','LineWidth',1.2);
% xlabel('Time (s)');
% ylabel('$\dot{\theta}$ (deg/s)','Interpreter','latex');
% title('Angular Velocity');
% legend('Actual','Estimated','Location','best');
% grid on;
% 
% % Sliding rod position
% subplot(2,2,3);
% plot(t,x,'-b','LineWidth',1.2);
% hold on;
% plot(t,x_hat,'--r','LineWidth',1.2);
% xlabel('Time (s)');
% ylabel('$x$ (m)','Interpreter','latex');
% title('Sliding Rod Position');
% legend('Actual','Estimated','Location','best');
% grid on;
% 
% % Sliding rod velocity
% subplot(2,2,4);
% plot(t,x_dot,'-b','LineWidth',1.2);
% hold on;
% plot(t,x_dot_hat,'--r','LineWidth',1.2);
% xlabel('Time (s)');
% ylabel('$\dot{x}$ (m/s)','Interpreter','latex');
% title('Sliding Rod Velocity');
% legend('Actual','Estimated','Location','best');
% grid on;
% 
% sgtitle('Full-Order Observer State Estimation');

%% Min Order Observer
kerC = null(C_real);
format bank;
T_inv = [1 0 0 0;
         0 0 -1 0;
         0 1 0 0;
         0 0 0 1];
T = T_inv^-1;
% Coordinate transformation
A_t = T*A*T_inv;
B_t = T*B;
C_t = C_real*T_inv;
% Partitioning
A_11 = A_t(1:2,1:2);
A_12 = A_t(1:2,3:4);
A_21 = A_t(3:4,1:2);
A_22 = A_t(3:4,3:4);

B_1 = B_t(1:2,:);
B_2 = B_t(3:4,:);

C_1 = C_t(:,1:2);

% Observer pole placement
p_obs_min = [-5 -6];

L_2 = -place(A_22.',A_12.',p_obs_min).';

% Minimal-order observer matrices
M = A_22 + L_2*A_12;

N = B_2 + L_2*B_1;

P = (A_21 + L_2*A_11 - A_22*L_2 ...
    - L_2*A_12*L_2)/C_1;

Q = T_inv*[zeros(2,2);
           eye(2)];

R = zeros(4,1);

S = T_inv*[inv(C_1);
          -L_2/C_1];



%% Minimal-Order Observer - State Estimation Comparison
% sim("MinOrderObserverFeedbackSlidingRod.slx",100);
% % Actual states
% theta     = rad2deg(data(:,1));
% theta_dot = rad2deg(data(:,2));
% x         = data(:,3);
% x_dot     = data(:,4);
% 
% % Directly measured states
% theta_measured = rad2deg(data_estimates(:,1));
% x_measured     = data_estimates(:,3);
% 
% % Estimated states
% theta_dot_hat = rad2deg(data_estimates(:,2));
% x_dot_hat     = data_estimates(:,4);
% 
% figure('Color','w');
% 
% % Angular position
% subplot(2,2,1);
% plot(t,theta,'-b','LineWidth',1.2);
% hold on;
% plot(t,theta_measured,'--r','LineWidth',1.2);
% xlabel('Time (s)');
% ylabel('$\theta$ (deg)','Interpreter','latex');
% title('Angular Position');
% legend('Actual','Measured','Location','best');
% grid on;
% 
% % Angular velocity
% subplot(2,2,2);
% plot(t,theta_dot,'-b','LineWidth',1.2);
% hold on;
% plot(t,theta_dot_hat,'--r','LineWidth',1.2);
% xlabel('Time (s)');
% ylabel('$\dot{\theta}$ (deg/s)','Interpreter','latex');
% title('Angular Velocity');
% legend('Actual','Estimated','Location','best');
% grid on;
% 
% % Sliding rod position
% subplot(2,2,3);
% plot(t,x,'-b','LineWidth',1.2);
% hold on;
% plot(t,x_measured,'--r','LineWidth',1.2);
% xlabel('Time (s)');
% ylabel('$x$ (m)','Interpreter','latex');
% title('Sliding Rod Position');
% legend('Actual','Measured','Location','best');
% grid on;
% 
% % Sliding rod velocity
% subplot(2,2,4);
% plot(t,x_dot,'-b','LineWidth',1.2);
% hold on;
% plot(t,x_dot_hat,'--r','LineWidth',1.2);
% xlabel('Time (s)');
% ylabel('$\dot{x}$ (m/s)','Interpreter','latex');
% title('Sliding Rod Velocity');
% legend('Actual','Estimated','Location','best');
% grid on;
% 
% sgtitle('Minimal-Order Observer State Reconstruction');

%% Full-order observer-based controller
A_FO = A_o + (B + L*D_real)*K;
B_FO = -L;
C_FO = K;
D_FO = zeros(1,2);

G_FO = tf(ss(A_FO,B_FO,C_FO,D_FO));

%% Minimum-order observer-based controller
A_MO = M + N*K*Q;
B_MO = P + N*K*S;
C_MO = K*Q;
D_MO = K*S;

G_MO = tf(ss(A_MO,B_MO,C_MO,D_MO));
fprintf('Full Order Observer\n');
disp(G_FO);
fprintf('Minimum Order Observer\n');
disp(G_MO);





