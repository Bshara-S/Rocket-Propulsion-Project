clear; clc; close all;

% --- נתוני הטיל (Sejil-2 Simulation) ---
global Re g0 R_specific Gamma_air
Re = 6371e3;            
g0 = 9.81;              
R_specific = 287;       
Gamma_air = 1.4;        

% מטען (Payload)
m_payload = 1000;       

% שלב 1 (Solid)
m_fuel1 = 14500;        
m_struct1 = 2500;       
t_burn1 = 63;           
Isp1 = 260;             % העליתי מעט כדי להגיע לטווח הרצוי
Thrust1 = (m_fuel1 * Isp1 * g0) / t_burn1; 
mdot1 = m_fuel1 / t_burn1;

% שלב 2 (Solid)
m_fuel2 = 4300;         
m_struct2 = 1300;       
t_burn2 = 55;           
Isp2 = 280;             % Isp אופייני לשלב שני בוואקום
Thrust2 = (m_fuel2 * Isp2 * g0) / t_burn2;
mdot2 = m_fuel2 / t_burn2;

% גיאומטריה
D = 1.25;               
Area = pi * (D/2)^2;    

% --- תנאי התחלה ---
alt0 = 50;              % גובה התחלתי
v0 = 30;                % מהירות התחלתית (ממש אחרי היציאה מהקני)
gamma0 = 87 * (pi/180); % זווית שיגור כמעט אנכית (כפי שביקשת)

% חישוב רכיבי מהירות
vr0 = v0 * sin(gamma0);
vtheta0 = v0 * cos(gamma0);
m_total_start = m_payload + m_fuel1 + m_struct1 + m_fuel2 + m_struct2;

y0 = [Re + alt0; 0; vr0; vtheta0; m_total_start]; 
options = odeset('Events', @groundEvent, 'RelTol', 1e-5, 'AbsTol', 1e-6);

% --- פרמטר ניהוג (Pitch Over) ---
% כדי לא להגיע לחלל החיצון (גובה > 600) ועדיין להגיע רחוק,
% אנחנו מפעילים "סיבוב מאולץ" בשלב הראשון.
% הערך הזה קובע כמה אגרסיבי הטיל "נשכב" על האופק.
global pitch_rate
pitch_rate = 0.65 * (pi/180); % מעלות לשנייה שהמחשב מוריד את האף

%% 1. שלב 1 (Boost + Pitch Over)
fprintf('Simulating Stage 1 (Active Pitching)...\n');
% כאן אנו שולחים פרמטר 1 לפונקציה שאומר "תפעיל ניהוג"
[t1, y1] = ode45(@(t,y) rocket_dynamics(t, y, Thrust1, mdot1, Area, true), [0 t_burn1], y0, options);

if y1(end, 1) <= Re
    error('הטיל התרסק בשלב 1');
end

%% 2. שלב הפרדה (Separation)
m_coast = y1(end, 5) - m_struct1;
y1_end = y1(end, :);
y1_end(5) = m_coast;

fprintf('Simulating Separation...\n');
[t_sep, y_sep] = ode45(@(t,y) rocket_dynamics(t, y, 0, 0, Area, false), [t1(end) t1(end)+3], y1_end, options);

%% 3. שלב 2 (Boost)
% בשלב השני בד"כ שומרים על זווית התקפה 0 (Gravity Turn טבעי)
y2_start = y_sep(end, :);
fprintf('Simulating Stage 2...\n');
[t2, y2] = ode45(@(t,y) rocket_dynamics(t, y, Thrust2, mdot2, Area, false), [t_sep(end) t_sep(end)+t_burn2], y2_start, options);

%% 4. שלב בליסטי (Re-entry)
m_warhead = m_payload; 
y2_end = y2(end, :);
y2_end(5) = m_warhead;

fprintf('Simulating Re-entry...\n');
[t3, y3] = ode45(@(t,y) rocket_dynamics(t, y, 0, 0, Area/4, false), [t2(end) 2500], y2_end, options);

%% יצירת גרפים
T = [t1; t_sep; t2; t3];
Y = [y1; y_sep; y2; y3];

Altitude = (Y(:,1) - Re) / 1000; 
Range = (Y(:,2) * Re) / 1000;    
Velocity = sqrt(Y(:,3).^2 + Y(:,4).^2);

max_alt = max(Altitude);
total_range = Range(end);

fprintf('\n---------------- RESULTS ----------------\n');
fprintf('Launch Angle: %.1f deg\n', gamma0 * 180/pi);
fprintf('Max Altitude: %.2f km (Target: <600)\n', max_alt);
fprintf('Total Range:  %.2f km (Target: 2000-2500)\n', total_range);
fprintf('Impact Speed: %.0f m/s (Mach %.1f)\n', Velocity(end), Velocity(end)/300);
fprintf('-----------------------------------------\n');

% גרף מסלול
figure(1);
plot(Range, Altitude, 'LineWidth', 2, 'Color', 'b'); hold on;
yline(600, '--r', '600km Limit');
grid on; axis equal;
ylim([0 max(Altitude)*1.2]);
xlabel('Range [km]'); ylabel('Altitude [km]');
title(['Sejil-2 Trajectory | Range: ' num2str(total_range, '%.0f') 'km | Alt: ' num2str(max_alt, '%.0f') 'km']);

% גרף מהירות
figure(2);
plot(T, Velocity, 'LineWidth', 2, 'Color', 'r');
grid on;
xlabel('Time [s]'); ylabel('Velocity [m/s]');
title('Velocity Profile');

%% --- משוואות דיפרנציאליות ---
function dydt = rocket_dynamics(t, y, Thrust, mdot, A_ref, active_pitch)
    global Re g0 pitch_rate
    
    r = y(1); theta = y(2); vr = y(3); vtheta = y(4); m = y(5);
    h = r - Re;
    v = sqrt(vr^2 + vtheta^2);
    
    % מודל אטמוספירה וגרר (כפי שביקשת)
    [rho, a_sound] = get_atmosphere(h);
    Mach = v / a_sound;
    Cd = get_drag_coefficient(Mach);
    Drag = 0.5 * rho * v^2 * Cd * A_ref;
    
    % כבידה
    g = g0 * (Re/r)^2;
    
    % זווית טיסה נוכחית
    if v == 0, gamma = pi/2; else, gamma = atan2(vr, vtheta); end
    
    % --- תוספת קריטית: ניהוג (Steering) ---
    % משוואת שינוי הזווית (Flight Path Angle equation)
    % אם active_pitch אמת, אנחנו מפעילים כוח מלאכותי להורדת האף
    
    gamma_dot_force = 0;
    if active_pitch
        % הטיל מתוכנת להוריד זווית בקצב קבוע כדי "לשטח" את המסלול
        % זה מדמה Thrust Vector Control
        gamma_dot_force = -pitch_rate; 
    end
    
    % משוואות התנועה בקואורדינטות פולאריות
    dvr = (vtheta^2 / r) - g + ((Thrust - Drag)/m) * sin(gamma);
    
    % משוואת המהירות המשיקית
    dvtheta = -(vr*vtheta)/r + ((Thrust - Drag)/m) * cos(gamma);
    
    % כאן אנו "מרמים" מעט את הטבע כדי לדמות הנחיה:
    % במקום לחשב את dgamma, אנו נותנים למשוואות המהירות לעבוד,
    % אבל אם יש ניהוג, אנו משנים את וקטור הדחף האפקטיבי.
    % במימוש פשוט יותר ל-ode45, הדרך הכי נקייה היא להניח
    % שהדחף לא לגמרי מקביל למהירות, אלא יש לו רכיב ניצב קטן.
    
    % מימוש פשוט:
    % אם אנחנו רוצים לכפות סיבוב, נוסיף רכיב מלאכותי למהירות המשיקית
    % או פשוט נניח שה-Gravity Turn חזק יותר.
    
    % כדי שהקוד יעבוד ב-ode בצורה יציבה, נשתמש בטריק של הטיית וקטור הדחף (TVC):
    % זווית הדחף תהיה מעט שונה מזווית המהירות
    if active_pitch
        thrust_angle = gamma - 0.05; % הטיית מנוע ב-3 מעלות בערך
        % חישוב מחדש של רכיבי הדחף עם הטיה
        F_r = Thrust * sin(thrust_angle);
        F_theta = Thrust * cos(thrust_angle);
        
        dvr = (vtheta^2 / r) - g + (F_r - Drag*sin(gamma))/m;
        dvtheta = -(vr*vtheta)/r + (F_theta - Drag*cos(gamma))/m;
    else
        % Gravity Turn רגיל (דחף עם המהירות)
        dvr = (vtheta^2 / r) - g + ((Thrust - Drag)/m) * sin(gamma);
        dvtheta = -(vr*vtheta)/r + ((Thrust - Drag)/m) * cos(gamma);
    end
    
    if m <= 0, mdot = 0; end
    dydt = [vr; vtheta/r; dvr; dvtheta; -mdot];
end

% --- פונקציות עזר (אטמוספירה וגרר) ---
function [rho, a] = get_atmosphere(h)
    global R_specific Gamma_air
    T0 = 288.15; P0 = 101325; g = 9.81; L = -0.0065;
    if h < 0, h=0; end
    if h <= 11000
        T = T0 + L*h;
        P = P0 * (T/T0)^(-g/(L*R_specific));
    elseif h <= 25000
        T = 216.65;
        P11 = P0 * (216.65/T0)^(-g/(L*R_specific));
        P = P11 * exp(-g*(h-11000)/(R_specific*T));
    else
        T = 220; % הערכה לאטמוספירה גבוהה
        rho = 1.225 * exp(-h/7200); % מודל דעיכה פשוט לגובה רב
        a = sqrt(Gamma_air * R_specific * T);
        return;
    end
    rho = P / (R_specific * T);
    a = sqrt(Gamma_air * R_specific * T);
end

function Cd = get_drag_coefficient(Mach)
    if Mach < 0.9, Cd = 0.3;
    elseif Mach < 1.2, Cd = 0.55; % שיא הגרר
    elseif Mach < 5, Cd = 0.25;
    else, Cd = 0.15; % גרר נמוך מאוד במהירויות היפר-קוליות
    end
end

function [value, isterminal, direction] = groundEvent(t, y)
    global Re
    value = y(1) - Re; 
    isterminal = 1;    
    direction = -1;    
end