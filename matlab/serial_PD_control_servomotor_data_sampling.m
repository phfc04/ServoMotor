close all
clear all
clc
%% datalogger
port = 'COM8';
filename="servomotor-datalogger"+string(datetime('now'),'yyyy-MM-dd-HHmmss')+".txt";
fid = fopen(filename, 'wt' );
%% executa aquisicoes
Ts=10e-3; %sampling time
runTime=20; %acquisition window in seconds
time=0:Ts:runTime; %timetag vector
N=numel(time); %total of samples
%% plot in real time
f = figure('Name', 'Interactive Plot', 'Position', [100 100 800 600]);
ax = axes('Parent', f, 'Box', 'on');
subplot(2,1,1)
grid on
h2 = animatedline('Color','m','LineWidth',2,'MaximumNumPoints', 500);
h3 = animatedline('Color','b','LineWidth',2,'MaximumNumPoints', 500);
xlabel('Time (s)')
ylabel('Angle (°)')
title('Real time')
subplot(2,1,2)
h1 = animatedline('Color','r','LineWidth',2,'MaximumNumPoints', 500);
xlabel('Time (s)')
ylabel('PWM (duty)')
%% PID control
Kp=0;
Ki=0; 
Kd=0;
alpha=1; %coef. filtro smoother (1=off, 0<alpha<1 = smoother)
dead_zone=100;
err_min=1;
%% calibration
valMin=150; %0deg
valMed=1419;%90deg
valMax=2914; %180deg
%% setpoint
%r=zeros(size(time));
T=5;
r=90+30*square(2*pi/T*time);
% r(time>=0)=90;
% r(time>=5)=150;
% r(time>=10)=30;
% r(time>=15)=120;
% r(time>=20)=60;
% r(time>=25)=90;
%% INTERFACE SERIAL
try
    s = serialport(port,115200);
    disp('Serial port opened successfully.');
catch ME
    disp(['Error: Could not open serial port. Is it the correct port?']);
    rethrow(ME);
end
pause(2)
flush(s, "input"); % Clears the input buffer
disp('flush serial...')
writeline(s,['P,' num2str(Kp)]) %set Kp gain
disp('set Kp...')
writeline(s,['I,' num2str(Ki)]) %set Ki gain
disp('set Ki...')
writeline(s,['D,' num2str(Kd)]) %set Kd gain
disp('set Kd...')
writeline(s,['a,' num2str(alpha)]) %set alpha for the smooth filter
disp('set alpha...')
writeline(s,['z,' num2str(dead_zone)]) %set dead zone
disp('set dead zone...')
writeline(s,['e,' num2str(err_min)])
disp('set error min...')
writeline(s,['m,' num2str(valMin)]) 
disp('set valMin (0deg)...')
writeline(s,['c,' num2str(valMed)]) 
disp('set valMed (90deg)...')
writeline(s,['M,' num2str(valMax)]) 
disp('set valMax (180deg)...')
%Create a "Send" button
sendBtn_plus = uicontrol('Parent', f, ...
                    'Style', 'pushbutton', ...
                    'String', 'Setpoint++', ...
                    'Position', [0 0 100 30], ...
                    'FontSize', 12);
sendBtn_minus = uicontrol('Parent', f, ...
                    'Style', 'pushbutton', ...
                    'String', 'Setpoint--', ...
                    'Position', [105 0 100 30], ...
                    'FontSize', 12);
% Assign the callback function to the button
sendBtn_plus.Callback = @(src, event) sendSerialData(s,'+');
sendBtn_minus.Callback = @(src, event) sendSerialData(s,'-');
disp('set setpoint...')
writeline(s, ['s,' num2str(r(1))]);
%pause(1)
setpoint=r(1);
disp('run...')
writeline(s,'1') %manda permissivo para o arduino começar executar controle
%% get data
for k=1:N
    row = str2double(strsplit(readline(s))); 
    if numel(row)>=4
    fprintf(fid, '%.f %.3f %.3f %.3f\n', row(1), row(2), row(3), row(4));
    subplot(2,1,1)
    addpoints(h2,k*Ts,row(3)); %angle
    addpoints(h3,k*Ts,row(4)); %setpoint
    subplot(2,1,2)
    addpoints(h1,k*Ts,row(2)); %duty
    drawnow limitrate
    end
    if (setpoint~=r(k))
        writeline(s, ['s,' num2str(r(k))]);
        setpoint=r(k);
    end
end
%% close serial communication
writeline(s,'0') %retira permissivo para o arduino começar executar controle
fclose(fid); %fecha arquivo txt
clear s %fecha porta serial
%%
close all
clc
data=load(filename);
%figure,plot(diff(data(:,1))/1000)
%Ts=floor(mean(diff(data(:,1))))/1000 %get sampling time
N=size(data,1);
time=0:Ts:(N-1)*Ts;
%%
u=data(:,2);
y=data(:,3);
setpoint=data(:,4);
%%
figure
subplot(2,1,1)
hold on
stairs(time,y,DisplayName='Output',linewidth=1.5);
stairs(time,setpoint,DisplayName='Setpoint',linewidth=1.5);
xlabel('Time(s)')
ylabel('Angle (°)')
legend
legend('location','best')
title('Acquired Data')
subplot(2,1,2)
stairs(time,u,DisplayName='Input',linewidth=1.5,color='r');
xlabel('Time(s)')
ylabel('PWM (duty)')
%stepinfo(y,time)
%%
% Define the sendSerialData function
function sendSerialData(serialPortHandle,cmd)
    % Get the text from the input box
    textToSend = cmd;

    % Write the text to the serial port
    writeline(serialPortHandle, textToSend);
end
