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
filename="servomotor-noise-datalogger"+string(datetime('now'),'yyyy-MM-dd-HHmmss')+".txt";
fid = fopen(filename, 'wt' );
%% executa aquisicoes
Ts=10e-3; %sampling time
runTime=50; %acquisition window in seconds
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
valMin=387; %0deg
valMed=1603;%90deg
valMax=2968; %180deg
writeline(s,['m,' num2str(valMin)])
disp('set valMin (0deg)...')
writeline(s,['c,' num2str(valMed)]) 
disp('set valMed (90deg)...')
writeline(s,['M,' num2str(valMax)])
disp('set valMax (180deg)...')
%% permissivo
writeline(s,'0')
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
stairs(time,y-mean(y),DisplayName='Output',linewidth=1.5);
xlabel('Time(s)')
ylabel('$\varepsilon$',Interpreter='latex')
title('Acquired Data (noise)')
subplot(2,1,2)
histogram(y-mean(y),'Normalization','pdf')
mu=0;
sigma=sqrt(var(y))
x = linspace(mu - 4*sigma, mu + 4*sigma, 100);
px = (1 / (sigma * sqrt(2*pi))) * exp(-0.5 * ((x - mu) / sigma).^2);
hold on
plot(x,px,linewidth=2,color='red')
xlim([mu-4*sigma mu+4*sigma])
title('Noise Histogram')
xlabel('$\varepsilon$',Interpreter='latex')
ylabel('$p(\varepsilon)$',Interpreter='latex')
