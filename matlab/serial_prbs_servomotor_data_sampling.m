close all
clear all
clc
%% INTERFACE SERIAL
port = 'COM8';
try
    s = serialport(port,115200);
    disp('Serial port opened successfully.');
catch ME
    disp(['Error: Could not open serial port. Is it the correct port?']);
    rethrow(ME);
end
pause(2)
%% datalogger
filename="servomotor-prbs-datalogger"+string(datetime('now'),'yyyy-MM-dd-HHmmss')+".txt";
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
xlabel('Time (s)')
ylabel('Angle (°)')
title('Real time')
subplot(2,1,2)
h1 = animatedline('Color','r','LineWidth',2,'MaximumNumPoints', 500);
xlabel('Time (s)')
ylabel('PWM (duty)')
%%
flush(s, "input"); % Clears the input buffer
%% calibration
valMin=845; %0deg
valMed=2112;%90deg
valMax=3910; %180deg
writeline(s,['m,' num2str(valMin)])
disp('set valMin (0deg)...')
writeline(s,['c,' num2str(valMed)]) 
disp('set valMed (90deg)...')
writeline(s,['M,' num2str(valMax)])
disp('set valMax (180deg)...')
%% permissivo
writeline(s,'1')
%% get data
for k=1:N
    row = str2double(strsplit(readline(s))); 
    fprintf(fid, '%.f %.3f %.3f\n', row(1), row(2), row(3));
    subplot(2,1,1)
    addpoints(h2,k*Ts,row(3)); %angle
    subplot(2,1,2)
    addpoints(h1,k*Ts,row(2)); %duty
    drawnow limitrate
end
%%
writeline(s,'0')
fclose(fid);
clear s
%%
close all
clc
%%
data=load(filename);
%figure,plot(diff(data(:,1))/1000)
Ts2=floor(mean(diff(data(:,1))))/1000 %get sampling time
if Ts2~=Ts
    warning('samples were lost during acquisition! Ts is not consistent.')
end
N=size(data,1);
time=0:Ts:(N-1)*Ts;
%%
u=data(:,2);
y=data(:,3);
%%
figure
subplot(2,1,1)
hold on
stairs(time,y,DisplayName='Output',linewidth=1.5);
xlabel('Time(s)')
ylabel('Angle (°)')
legend
legend('location','best')
title('Acquired Data')
subplot(2,1,2)
stairs(time,u,DisplayName='Input',linewidth=1.5,color='r');
xlabel('Time(s)')
ylabel('PWM (duty)')
