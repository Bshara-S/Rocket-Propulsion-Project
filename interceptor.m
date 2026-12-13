clear; clc; close all;

%% --- הגדרות כלליות וקבועים ---
global Re g0 R_specific Gamma_air
Re = 6371e3;            % רדיוס כדור הארץ [m]
g0 = 9.81;              % תאוצת כובד [m/s^2]
R_specific = 287;       % קבוע גזים לאוויר
Gamma_air = 1.4;        % יחס קיבולי חום

%% ========================================================================
%% חלק 1: סימולציית טיל המטרה (Sejil-2)
%% ========================================================================
fprintf('Simulating Target Missile...\n');
% נתוני מטרה
m_payload = 1000;
% שלב 1
m_fuel1 = 14500; m_struct1 = 2500; t_burn1 = 63; Isp1 = 260;
Thrust1 = (m_fuel1 * Isp1 * g0) / t_burn1; mdot1 = m_fuel1 / t_burn1;
% שלב 2
m_fuel2 = 4300; m_struct2 = 1300; t_burn2 = 55; Isp2 = 280;
Thrust2 = (m_fuel2 * Isp2 * g0) / t_burn2; mdot2 = m_fuel2 / t_burn2;
Area_target = pi * (1.25/2)^2;

% תנאי התחלה למטרה
y0_target = [Re+50; 0; 30*sin(87*pi/180); 30*cos(87*pi/180); m_payload+m_fuel1+m_struct1+m_fuel2+m_struct2];
opts = odeset('Events', @groundEvent, 'RelTol', 1e-4, 'AbsTol', 1e-4);

% הרצת שלב 1
[t1, y1] = ode45(@(t,y) rocket_dynamics(t, y, Thrust1, mdot1, Area_target, true), [0 t_burn1], y0_target, opts);

% הפרדה
y1_end = y1(end, :); y1_end(5) = y1_end(5) - m_struct1;
[t_sep, y_sep] = ode45(@(t,y) rocket_dynamics(t, y, 0, 0, Area_target, false), [t1(end) t1(end)+3], y1_end, opts);

% שלב 2
y2_start = y_sep(end, :);
[t2, y2] = ode45(@(t,y) rocket_dynamics(t, y, Thrust2, mdot2, Area_target, false), [t_sep(end) t_sep(end)+t_burn2], y2_start, opts);

% שלב בליסטי
y2_end = y2(end, :); y2_end(5) = m_payload;
[t3, y3] = ode45(@(t,y) rocket_dynamics(t, y, 0, 0, Area_target/4, false), [t2(end) 2000], y2_end, opts);

% איחוד נתונים (שימוש ב-2:end מונע נקודות זמן כפולות)
T_target = [t1; t_sep(2:end); t2(2:end); t3(2:end)];
Y_target = [y1; y_sep(2:end,:); y2(2:end,:); y3(2:end,:)];

Alt_target = (Y_target(:,1) - Re)/1000;    
Range_target = (Y_target(:,2) * Re)/1000; 

%% ========================================================================
%% חלק 2: תכנון מנוע המיירט (בליסטיקה פנימית)
%% ========================================================================
fprintf('Simulating Interceptor Engine...\n');
rho_p = 1750; c_star = 1580; n = 0.4;
D_out = 0.55; d_in = 0.18; L_grain = 2.8;
D_throat = 0.145; A_throat = pi * (D_throat/2)^2;

dt_burn = 0.005; time = 0; m_prop_consumed = 0;
% אתחול מערכים לשמירה
Rec_Time = []; Rec_Thrust = []; Rec_mdot = []; 
Rec_Pc = []; Rec_rdot = []; Rec_Cf = [];

while d_in < D_out && L_grain > 0
    A_burn = pi * d_in * L_grain + 2 * (pi/4 * (D_out^2 - d_in^2));
    
    a_SI = 0.0035 / (101325^0.4); 
    Kn = A_burn / A_throat;
    Pc = (Kn * rho_p * a_SI * c_star)^(1/(1-n)); 
    
    r_dot = a_SI * Pc^n; 
    mdot = r_dot * A_burn * rho_p;
    
    Cf = 1.55; % הנחה למנוע ואקום
    Thrust = Cf * Pc * A_throat;
    
    % שמירת נתונים לגרפים
    Rec_Time = [Rec_Time; time];
    Rec_Pc = [Rec_Pc; Pc/101325];       % atm
    Rec_Thrust = [Rec_Thrust; Thrust/1000]; % kN
    Rec_mdot = [Rec_mdot; mdot];
    Rec_rdot = [Rec_rdot; r_dot*100];   % cm/s
    Rec_Cf = [Rec_Cf; Cf];
    
    % Burnback
    dr = r_dot * dt_burn;
    d_in = d_in + 2*dr;    
    L_grain = L_grain - 2*dr; 
    
    m_prop_consumed = m_prop_consumed + mdot * dt_burn;
    time = time + dt_burn;
end

%% ========================================================================
%% חלק 3: חישוב מסלול היירוט
%% ========================================================================
% מציאת חלון יירוט
target_descent_idx = find(Alt_target(100:end) < 110 & Alt_target(100:end) > 90 & T_target(100:end) > 200);
intercept_idx = target_descent_idx(round(length(target_descent_idx)/2)) + 100;

h_intercept_est = Alt_target(intercept_idx);
r_intercept_est = Range_target(intercept_idx);
t_intercept_est = T_target(intercept_idx);

% הגדרת המיירט
m_struct_int = 180; 
m_total_int = m_struct_int + m_prop_consumed;
A_ref_int = pi * (D_out/2)^2;

% נתוני שיגור
launch_angle_deg = 82; 
launch_angle = launch_angle_deg * (pi/180);
time_to_intercept = 50; 
t_launch = t_intercept_est - time_to_intercept - 20; 

launch_pos_x = r_intercept_est - 15; 
theta_launch = (launch_pos_x * 1000) / Re;

y0_int = [Re+50; theta_launch; 10*sin(launch_angle); 10*cos(launch_angle); m_total_int];

% הרצה (זמן ארוך - 125 שניות)
opts_int = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);
[t_int, y_int] = ode45(@(t,y) interceptor_dynamics(t, y, Rec_Time, Rec_Thrust, Rec_mdot, A_ref_int, m_struct_int), ...
    [0 125], y0_int, opts_int);

Alt_int = (y_int(:,1) - Re)/1000;
Range_int = (y_int(:,2) * Re)/1000;
T_int_abs = t_launch + t_int;

%% ========================================================================
%% חלק 4: חישוב פגיעה מדויק ("הכוכב")
%% ========================================================================
Range_target_at_int_time = interp1(T_target, Range_target, T_int_abs, 'linear', 'extrap');
Alt_target_at_int_time = interp1(T_target, Alt_target, T_int_abs, 'linear', 'extrap');

distances = sqrt((Range_int - Range_target_at_int_time).^2 + (Alt_int - Alt_target_at_int_time).^2);
[min_miss, idx_hit] = min(distances);

Real_Hit_Range = Range_int(idx_hit);
Real_Hit_Alt = Alt_int(idx_hit);

fprintf('Interceptor Simulations Complete. Miss Distance: %.2f km\n', min_miss);

%% ========================================================================
%% חלק 5: הצגת הגרפים
%% ========================================================================
% --- גרף 1: ביצועי מנוע המיירט (החזרתי את זה!) ---
figure('Name', 'Interceptor Motor Performance', 'Color', 'w');
subplot(3,2,1); plot(Rec_Time, Rec_Pc, 'LineWidth', 2); grid on;
ylabel('Pc [atm]'); title('Chamber Pressure');

subplot(3,2,2); plot(Rec_Time, Rec_Thrust, 'LineWidth', 2, 'Color', 'r'); grid on;
ylabel('Thrust [kN]'); title('Thrust');

subplot(3,2,3); plot(Rec_Time, Rec_Cf, 'LineWidth', 2, 'Color', 'm'); grid on;
ylabel('Cf [-]'); title('Thrust Coefficient');

subplot(3,2,4); plot(Rec_Time, Rec_rdot, 'LineWidth', 2, 'Color', 'g'); grid on;
ylabel('Burn Rate [cm/s]'); title('Burn Rate');

subplot(3,2,5); plot(Rec_Time, Rec_mdot, 'LineWidth', 2, 'Color', 'k'); grid on;
xlabel('Time [s]'); ylabel('Mass Flow [kg/s]'); title('Mass Flow Rate');

% --- גרף 2: תרחיש היירוט ---
figure('Name', 'Interception Scenario', 'Color', 'w');
plot(Range_target, Alt_target, 'b', 'LineWidth', 2); hold on;
plot(Range_int, Alt_int, 'r', 'LineWidth', 2.5);
plot(Real_Hit_Range, Real_Hit_Alt, 'p', 'MarkerSize', 20, 'MarkerFaceColor', 'y', 'MarkerEdgeColor', 'k');
yline(100, '--k', 'Karman Line');
grid on; axis equal;
xlabel('Range [km]'); ylabel('Altitude [km]');
title(['Interception Scenario (Miss: ' num2str(min_miss, '%.2f') ' km)']);
legend('Target', 'Interceptor', 'Hit Point');
xlim([Real_Hit_Range - 200, Real_Hit_Range + 200]); ylim([0, 160]);

%% ========================================================================
%% פונקציות עזר
%% ========================================================================
function dydt = interceptor_dynamics(t, y, T_data, F_data, mdot_data, A_ref, m_dry)
    global Re g0
    r = y(1); vr = y(3); vtheta = y(4); m = y(5);
    if t <= T_data(end)
        Thrust = interp1(T_data, F_data, t) * 1000; 
        mdot = interp1(T_data, mdot_data, t);
    else
        Thrust = 0; mdot = 0;
    end
    if m <= m_dry, Thrust=0; mdot=0; end 
    h = r - Re; v = sqrt(vr^2 + vtheta^2);
    [rho, ~] = get_atmosphere(h);
    Drag = 0.5 * rho * v^2 * 0.4 * A_ref;
    g = g0 * (Re/r)^2;
    if v == 0, gamma = pi/2; else, gamma = atan2(vr, vtheta); end
    dvr = (vtheta^2 / r) - g + ((Thrust - Drag)/m) * sin(gamma);
    dvtheta = -(vr*vtheta)/r + ((Thrust - Drag)/m) * cos(gamma);
    dydt = [vr; vtheta/r; dvr; dvtheta; -mdot];
end

function dydt = rocket_dynamics(t, y, Thrust, mdot, A_ref, active_pitch)
    global Re g0
    r = y(1); vr = y(3); vtheta = y(4); m = y(5);
    h = r - Re; v = sqrt(vr^2 + vtheta^2);
    [rho, a_sound] = get_atmosphere(h);
    Mach = v / a_sound;
    if Mach < 1, Cd=0.3; elseif Mach < 5, Cd=0.2; else, Cd=0.1; end
    Drag = 0.5 * rho * v^2 * Cd * A_ref;
    g = g0 * (Re/r)^2;
    if v == 0, gamma = pi/2; else, gamma = atan2(vr, vtheta); end
    if active_pitch
        angle_thrust = gamma - 0.05;
        F_r = Thrust * sin(angle_thrust); F_th = Thrust * cos(angle_thrust);
        dvr = (vtheta^2 / r) - g + (F_r - Drag*sin(gamma))/m;
        dvtheta = -(vr*vtheta)/r + (F_th - Drag*cos(gamma))/m;
    else
        dvr = (vtheta^2 / r) - g + ((Thrust - Drag)/m) * sin(gamma);
        dvtheta = -(vr*vtheta)/r + ((Thrust - Drag)/m) * cos(gamma);
    end
    if m<=0, mdot=0; end
    dydt = [vr; vtheta/r; dvr; dvtheta; -mdot];
end

function [rho, a] = get_atmosphere(h)
    global R_specific Gamma_air
    if h < 0, h=0; end
    if h <= 11000
        T = 288.15 - 0.0065*h;
        P = 101325 * (T/288.15)^5.256;
    elseif h > 11000 && h <= 25000 
         T = 216.65;
         P = 22632 * exp(-9.81 * (h - 11000) / (287 * T));
    else 
        T = 220; rho = 1.225 * exp(-h/7200); 
        a = sqrt(Gamma_air * R_specific * T); return;
    end
    rho = P / (R_specific * T);
    a = sqrt(Gamma_air * R_specific * T);
end

function [value, isterminal, direction] = groundEvent(t, y)
    global Re; value = y(1) - Re; isterminal = 1; direction = -1;
end