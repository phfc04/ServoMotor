close all
clear all
clc
format long g
%%
load p_opt
%%
b=p_opt(1)
R=p_opt(2)
L=p_opt(3)
J=p_opt(4)
kb=p_opt(5)
kt=p_opt(6)
ka=p_opt(7)
%%
A=[0 1 0;...
    0 -b/J kt/J;...
    0 -kb/L -R/L];
B=[0 0 ka/L]';
H=[1 0 0];
D=0;
Ts=0.01;
[Ad,Bd]=c2d(A,B,Ts)
%%
td=0:Ts:20;
N=numel(td);
n=3;
m=zeros(1,N); %estado do integrador
r=zeros(1,N); %sinal de referência
x=zeros(n,N); %estado do sistema
hx=zeros(n,N); %estado do sistema
y=zeros(1,N); %saida do sistema
hy=zeros(1,N); %saida do sistema
u=zeros(1,N); %sinal de controle
%% condicao para rastreamento
rank([eye(n)-Ad -Bd;H zeros(1,1)])
%% sistema aumentado
Acal=[Ad zeros(n,1);-H eye(1)];
Bcal=[Bd;zeros(1)];
%% LQR
Qlqr=blkdiag(0,0.1,0,10);
Rlqr=0.01*eye(1);
Kcal=dlqr(Acal,Bcal,Qlqr,Rlqr); %LQR infinite horizon
K=Kcal(1:n)
Ki=-Kcal(n+1)
%% Kalman Filter
Qkf=1e-2*eye(3);
Rkf=0.4^2;
Lkf=dlqr(Ad',H',Qkf,Rkf)' %Kalman filter infinite horizon
save gains K Ki Lkf
%% cond. inicial real
x(:,1)=[30 0 0]';
%% cond. inicial do observador
hx(:,1)=[0 0 0]';
%r=90*ones(size(td_train));%;+30*square(2*pi/5*td_train);
r=90+30*square(2*pi/5*td);
for k=1:N
 %% sistema real
 u(k)=-K*hx(:,k)+Ki*m(k);
 x(:,k+1)=Ad*x(:,k)+Bd*u(k)+sqrtm(Qkf)*randn(3,1);
 y(k)=H*x(:,k)+sqrtm(Rkf)*randn;
 m(k+1)=m(k)+r(k)-y(k);
 %% observador
 hx(:,k+1)=Ad*hx(:,k)+Bd*u(k)+Lkf*(y(k)-H*hx(:,k));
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
legend('x_1','hx_1')
ylabel('$\theta$',Interpreter='latex')
subplot(3,1,2)
stairs(x(2,:),'LineWidth',1.5)
hold on
stairs(hx(2,:),'--','LineWidth',1.5)
xlim([0 N])
grid on
legend('x_2','hx_2')
ylabel('$\dot{\theta}$',Interpreter='latex')
subplot(3,1,3)
stairs(x(3,:),'LineWidth',1.5)
hold on
stairs(hx(3,:),'--','LineWidth',1.5)
xlim([0 N])
grid on
legend('x_3','hx_3')
%suptitle('System states')
ylabel('i')
%%
figure
stairs(td,y,DisplayName='output')
hold on
stairs(td,hy,'--',DisplayName='Estimated Output')
stairs(td,r,DisplayName='setpoint')
legend
%%
figure
stairs(td,u)
title('Control Effort')
xlabel('time(s)')
ylabel('u')
