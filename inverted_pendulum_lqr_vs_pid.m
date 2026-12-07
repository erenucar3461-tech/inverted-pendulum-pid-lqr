%% Motorlu Araba Üzerinde Ters Sarkaç: LQR vs PID Kontrolcü Karþýlaþtýrmasý
% Yazar: Eren Uçar
% Açýklama: Doðrusal olmayan ters sarkaç sisteminin lineerleþtirilmiþ durum-uzayý
% modeli üzerinde LQR ve PID kontrolcü performanslarýnýn karþýlaþtýrýlmasý.

clear; clc; close all;

%% 1. Fiziksel Sistem Parametreleri
M = 0.5;    % Araba kütlesi (kg)
m = 0.2;    % Sarkaç kütlesi (kg)
b = 0.1;    % Araba sürtünme katsayýsý (N/m/s)
I = 0.006;  % Sarkaç eylemsizlik momenti (kg.m^2)
g = 9.81;   % Yerçekimi ivmesi (m/s^2)
l = 0.3;    % Sarkaç kütle merkezi uzunluðu (m)

p = I*(M+m) + M*m*l^2; % Payda sabiti

%% 2. Durum-Uzayý (State-Space) Matrisleri
% Durum vektörü x = [x; x_dot; phi; phi_dot] (phi: dikey eksenden sapma açýsý)
A = [0,      1,              0,           0;
     0, -(I+m*l^2)*b/p,  (m^2*g*l^2)/p,   0;
     0,      0,              0,           1;
     0, -(m*l*b)/p,    m*g*l*(M+m)/p,     0];

B = [     0;
     (I+m*l^2)/p;
          0;
        m*l/p];

C = [1, 0, 0, 0;   % Çýkýþ 1: Araba pozisyonu (x)
     0, 0, 1, 0];  % Çýkýþ 2: Sarkaç açýsý (phi)

D = [0; 0];

sys_ss = ss(A, B, C, D);

%% 3. LQR (Linear Quadratic Regulator) Tasarýmý
Q = diag([10, 1, 100, 1]); % Pozisyon ve açý hatasý aðýrlýk matrisi
R = 0.1;                   % Kontrol eforu (kuvvet) aðýrlýðý
K_lqr = lqr(A, B, Q, R);

Ac_lqr = A - B*K_lqr;
sys_lqr = ss(Ac_lqr, B, C, D);

%% 4. PID Kontrolcü Tasarýmý (Sarkaç Açýsý Kontrolü)
s = tf('s');
P_pend = (m*l*s/p) / (s^3 + (b*(I+m*l^2))*s^2/p - ((M+m)*m*g*l)*s/p - b*m*g*l/p);
Kp = 100; Ki = 1; Kd = 20;
C_pid = pid(Kp, Ki, Kd);
T_pid = feedback(P_pend, C_pid);

%% 5. Simülasyon ve Görselleþtirme (Baþlangýç Sapmasý: 0.2 rad ~ 11.5 derece)
t = 0:0.01:5;
x0 = [0; 0; 0.2; 0]; % Sarkaç 0.2 radyan eðik baþlýyor

[y_lqr, t_lqr] = initial(sys_lqr, x0, t);
[y_pid, t_pid] = impulse(0.2 * T_pid, t); % Eþdeðer darbe bozucusu yanýtý

figure('Color', 'w', 'Position', [100, 100, 900, 500]);

subplot(2,1,1);
plot(t_lqr, y_lqr(:,2) * (180/pi), 'b', 'LineWidth', 2); hold on;
plot(t_pid, y_pid * (180/pi), 'r--', 'LineWidth', 1.8);
grid on;
title('Sarkaç Açýsý Dengeleme Performansý (LQR vs PID)');
ylabel('Açý Sapmasý (Derece)');
legend('LQR Kontrolcü', 'PID Kontrolcü', 'Location', 'Northeast');

subplot(2,1,2);
plot(t_lqr, y_lqr(:,1), 'k', 'LineWidth', 2);
grid on;
title('LQR Kontrol Altýnda Araba Pozisyonu');
xlabel('Zaman (saniye)');
ylabel('Pozisyon (metre)');