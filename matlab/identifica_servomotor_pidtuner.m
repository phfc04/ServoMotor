close all
clear all
clc
%% train data (PRBS)
data=load(['servomotor-prbs-datalogger2025-10-16-224804.txt']);
Ts=floor(mean(diff(data(:,1))))/1000; %get sampling time
N=size(data,1);
u_train=detrend(data(:,2));
y_train=detrend(data(:,3)); 
data_train=iddata(y_train,u_train,Ts);
td_train=0:Ts:(N-1)*Ts;
%% estima FT
Options = tfestOptions;
Gident = tfest(data_train, 3, 0, Options,'Ts',Ts)
yident=lsim(Gident,u_train,td_train);
figure
stairs(td_train,y_train,'linewidth',2,DisplayName='Real')
hold on
stairs(td_train,yident,'linewidth',2,DisplayName='Identificado')
legend
title('Train Dataset')
grid on
save 'Gident' Gident Ts
%%
%pidTuner(Gident,'PD')
[Ad,Bd,H,D]=tf2ss(Gident.Numerator,Gident.Denominator)
rank(ctrb(Ad,Bd))
%%
td_train=0:Ts:20;
N=numel(td_train);
m=zeros(1,N); %estado do integrador
r=zeros(1,N); %sinal de referência
x=zeros(3,N); %estado do sistema
hx=zeros(3,N); %estado do sistema
y=zeros(1,N); %saida do sistema
hy=zeros(1,N); %saida do sistema
u=zeros(1,N); %sinal de controle
%% condicao para rastreamento
rank([eye(3)-Ad -Bd;H zeros(1,1)])
%% sistema aumentado
Acal=[Ad zeros(3,1);-H eye(1)];
Bcal=[Bd;zeros(1)];
Q=blkdiag(eye(3)*8e-6,0.01);
R=eye(1);
Kcal=dlqr(Acal,Bcal,Q,R);
K=Kcal(1:3);
Ki=-Kcal(4);
L=dlqr(Ad',H',eye(3),1e-2)';
%% cond. inicial real
x(:,1)=[10 10 10]';
%% cond. inicial do observador
hx(:,1)=[0 0 0]';
%r=90*ones(size(td_train));%;+30*square(2*pi/5*td_train);
r=90+30*square(2*pi/5*td_train);
for k=1:N
 %% sistema real
 u(k)=-K*hx(:,k)+Ki*m(k);
 x(:,k+1)=Ad*x(:,k)+Bd*u(k);
 y(k)=H*x(:,k);
 m(k+1)=m(k)+r(k)-y(k);
 % xcal=[x(:,k);m(k)];xcal2=[x(:,k+1);m(k+1)];
 % xcal=(Acal-Bcal*Kcal)*xcal+[zeros(3,1);1]*r(k)

 %% observador
 hx(:,k+1)=Ad*hx(:,k)+Bd*u(k)+L*(y(k)-H*hx(:,k));
 hy(k)=H*hx(:,k);
end
%%
figure
subplot(3,1,1)
stairs(x(1,:),'LineWidth',1.5)
hold on
stairs(hx(1,:),'--','LineWidth',1.5)
xlim([0 N])
grid on
%legend('x_1','hx_1')
subplot(3,1,2)
stairs(x(2,:),'LineWidth',1.5)
hold on
stairs(hx(2,:),'--','LineWidth',1.5)
xlim([0 N])
grid on
%legend('x_2','hx_2')
subplot(3,1,3)
stairs(x(3,:),'LineWidth',1.5)
hold on
stairs(hx(3,:),'--','LineWidth',1.5)
xlim([0 N])
grid on
%legend('x_3','hx_3')
suptitle('Observador de Estados')
%%
figure
stairs(td_train,y,DisplayName='output')
hold on
stairs(td_train,hy,'--',DisplayName='Estimated Output')
stairs(td_train,r,DisplayName='setpoint')
legend
%%
figure
stairs(td_train,u)
