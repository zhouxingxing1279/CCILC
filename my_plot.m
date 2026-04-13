clear 
clc

CycleLength_None=30;
load my_None.mat;
my_None_ATE=ATE;
my_None_Ykx=Ykx;
my_None_Yky=Yky;
my_None_ATEx=ATEx;
my_None_ATEy=ATEy;
load DILC_None.mat;
DILC_None_ATE=ATE;
DILC_None_ATEx=ATEx;
DILC_None_ATEy=ATEy;
DILC_None_Ykx=Ykx;
DILC_None_Yky=Yky;
t=0:0.2:40;

% R=10;
% Yrx=R*sin(0.25*0.1*pi*t);
% Yry=R*cos(0.25*0.1*pi*t);
R=5;
Yrx=R*sin(0.25*0.25*pi*t);
Yry=R*cos(0.25*0.25*pi*t);

% CycleLength_INT=30;
load my_INT.mat;
my_INT_ATE=ATE;
my_INT_ATEx=ATEx;
my_INT_ATEy=ATEy;
my_INT_Ykx=Ykx;
my_INT_Yky=Yky;
load DILC_INT.mat;
DILC_INT_ATE=ATE;
DILC_INT_ATEx=ATEx;
DILC_INT_ATEy=ATEy;
DILC_INT_Ykx=Ykx;
DILC_INT_Yky=Yky;
% %%
figure(1);
set(gcf, 'name', '非积分系统圆弧轮廓ATE');
plot([1:1:CycleLength_None],my_None_ATE(1:30)','k',[1:1:CycleLength_None],DILC_None_ATE(1:30)','b','Marker','.','MarkerSize',20,'LineWidth',2);
legend("my ATE","DILC ATE");


%%
% 
% figure(2);
% set(gcf, 'name', '非积分系统x轴ATE');
% plot([1:1:CycleLength_None],my_None_ATEx','r:',[1:1:CycleLength_None],DILC_None_ATEx','g*','LineWidth',2);
% legend("my ATEx","DILC ATEx");
% %%
% 
% figure(3);
% set(gcf, 'name', '非积分系统y轴ATE');
% plot([1:1:CycleLength_None],my_None_ATEy','r:',[1:1:CycleLength_None],DILC_None_ATEy','g.','LineWidth',2);
% legend("my ATEy","DILC ATEy");
% 
% 
% %%
% 
% figure(4);
% set(gcf, 'name', '积分系统圆弧轮廓ATE');
% plot([1:1:CycleLength_INT],my_INT_ATE(1:200),[1:1:CycleLength_INT],DILC_INT_ATE(1:200),'LineWidth',2);
% legend("所提算法","对比方法跟踪误差");
% xlabel("迭代次数")
% ylabel("跟踪误差");
% 
% 
%%

% figure(5);
% set(gcf, 'name', '积分系统x轴ATE');
% plot([1:1:CycleLength_INT],my_INT_ATEx(1:300),[1:1:CycleLength_INT],DILC_INT_ATEx(1:300),'LineWidth',2);
% legend("提出方法跟踪误差","对比方法跟踪误差");
% xlabel("迭代次数");
% ylabel("跟踪误差");
%%
% figure(6);
% set(gcf, 'name', '积分系统y轴ATE');
% plot([1:1:CycleLength_INT],my_INT_ATEy(1:300),[1:1:CycleLength_INT],DILC_INT_ATEy(1:300),'LineWidth',2);
% legend("提出方法跟踪误差","对比方法跟踪误差");
% xlabel("迭代次数");
% ylabel("跟踪误差");
%%
figure(7);
subplot(2,2,1);
set(gcf, 'name', '非积分系统x轴输出');
plot(t,Yrx,'r',t,my_None_Ykx(:,1),'k--',t,DILC_None_Ykx(:,1),'b:','LineWidth',2);
legend("Desired output","Real output","对比输出");
xlabel("batch 1");
subplot(2,2,2);
set(gcf, 'name', '非积分系统x轴输出');
plot(t,Yrx,'r',t,my_None_Ykx(:,10),'k--',t,DILC_None_Ykx(:,10),'b:','LineWidth',2);
legend("Desired output","Real output","对比输出");
xlabel("batch 10");
subplot(2,2,3);
set(gcf, 'name', '非积分系统x轴输出');
plot(t,Yrx,'r',t,my_None_Ykx(:,20),'k--',t,DILC_None_Ykx(:,20),'b:','LineWidth',2);
legend("Desired output","Real output","对比输出");
xlabel("batch 30");
subplot(2,2,4);
set(gcf, 'name', '非积分系统x轴输出');
plot(t,Yrx,'r',t,my_None_Ykx(:,30),'k--',t,DILC_None_Ykx(:,30),'b:','LineWidth',2);
legend("Desired output","Real output","对比输出");
xlabel("batch 50");
% % 
% % 
% % 
 %%
figure(8);
subplot(2,2,1);
set(gcf, 'name', '非积分系统y轴输出');
plot(t,Yry,'r',t,my_None_Yky(:,1),'k--',t,DILC_None_Yky(:,1),'b:','LineWidth',2);
legend("Desired output","Real output","对比输出");
xlabel("batch 1");
subplot(2,2,2);
set(gcf, 'name', '非积分系统y轴输出');
plot(t,Yry,'r',t,my_None_Yky(:,10),'k--',t,DILC_None_Yky(:,10),'b:','LineWidth',2);
legend("Desired output","Real output","对比输出");
xlabel("batch 10");
subplot(2,2,3);
set(gcf, 'name', '非积分系统y轴输出');
plot(t,Yry,'r',t,my_None_Yky(:,20),'k--',t,DILC_None_Yky(:,20),'b:','LineWidth',2);
legend("Desired output","Real output","对比输出");
xlabel("batch 30");
subplot(2,2,4);
set(gcf, 'name', '非积分系统y轴输出');
plot(t,Yry,'r',t,my_None_Yky(:,30),'k--',t,DILC_None_Yky(:,30),'b:','LineWidth',2);
legend("Desired output","Real output","对比输出");
xlabel("batch 50");



%%
% figure(9);
% set(gcf, 'name', '积分系统x轴输出');
% subplot(2,2,1);
% plot(t,Yrx,'r',t,my_INT_Ykx(:,1),'k--',t,DILC_INT_Ykx(:,1),'b:','LineWidth',2);
% legend("参考输出","提出方法的输出","对比方法的输出");
% xlabel("第1次迭代");
% ylabel("速度");
% subplot(2,2,2);
% plot(t,Yrx,'r',t,my_INT_Ykx(:,50),'k--',t,DILC_INT_Ykx(:,50),'b:','LineWidth',2);
% legend("参考输出","提出方法的输出","对比方法的输出");
% xlabel("第50次迭代");
% ylabel("速度");
% subplot(2,2,3);
% plot(t,Yrx,'r',t,my_INT_Ykx(:,100),'k--',t,DILC_INT_Ykx(:,100),'b:','LineWidth',2);
% legend("参考输出","提出方法的输出","对比方法的输出");
% xlabel("第100次迭代");
% ylabel("速度");
% subplot(2,2,4);
% plot(t,Yrx,'r',t,my_INT_Ykx(:,200),'k--',t,DILC_INT_Ykx(:,200),'b:','LineWidth',2);
% legend("参考输出","提出方法的输出","对比方法的输出");
% xlabel("第200次迭代");
% ylabel("速度");
% %
% figure(10);
% set(gcf, 'name', '积分系统y轴输出');
% subplot(2,2,1);
% plot(t,Yry,'r',t,my_INT_Yky(:,1),'k--',t,DILC_INT_Yky(:,1),'b:','LineWidth',2);
% legend("参考输出","提出方法的输出","对比方法的输出");
% xlabel("第1次迭代");
% ylabel("速度");
% subplot(2,2,2);
% plot(t,Yry,'r',t,my_INT_Yky(:,50),'k--',t,DILC_INT_Yky(:,50),'b:','LineWidth',2);
% legend("参考输出","提出方法的输出","对比方法的输出");
% xlabel("第50次迭代");
% ylabel("速度");
% subplot(2,2,3);
% plot(t,Yry,'r',t,my_INT_Yky(:,100),'k--',t,DILC_INT_Yky(:,100),'b:','LineWidth',2);
% legend("参考输出","提出方法的输出","对比方法的输出");
% xlabel("第100次迭代");
% ylabel("速度");
% subplot(2,2,4);
% plot(t,Yry,'r',t,my_INT_Yky(:,200),'k--',t,DILC_INT_Yky(:,200),'b:','LineWidth',2);
% legend("参考输出","提出方法的输出","对比方法的输出");
% xlabel("第200次迭代");
% ylabel("速度");

% %
% figure(13);
% set(gcf, 'name', '非积分系统圆弧输出');
% subplot(2,2,1);
% plot(my_None_Ykx(:,1),my_None_Yky(:,1),'k:',Yrx,Yry,'LineWidth',2);
% subplot(2,2,2);
% plot(my_None_Ykx(:,10),my_None_Yky(:,10),'k:',Yrx,Yry,'LineWidth',2);
% subplot(2,2,3);
% plot(my_None_Ykx(:,30),my_None_Yky(:,30),'k:',Yrx,Yry,'LineWidth',2);
% subplot(2,2,4);
% plot(my_None_Ykx(:,50),my_None_Yky(:,50),'k:',Yrx,Yry,'LineWidth',2);


%%
% figure(14);
% set(gcf, 'name', '积分系统圆弧输出');
% subplot(2,2,1);
% plot(Yrx,Yry,'r',my_INT_Ykx(:,1),my_INT_Yky(:,1),'k--',DILC_INT_Ykx(:,1),DILC_INT_Yky(:,1),'b:','LineWidth',2);
% legend("参考输出","提出方法的输出","对比方法的输出");
% xlabel("第1次迭代");
% ylabel("速度");
% subplot(2,2,2);
% plot(Yrx,Yry,'r',my_INT_Ykx(:,50),my_INT_Yky(:,50),'k--',DILC_INT_Ykx(:,50),DILC_INT_Yky(:,50),'b:','LineWidth',2);
% legend("参考输出","提出方法的输出","对比方法的输出");
% xlabel("第50次迭代");
% ylabel("速度");
% subplot(2,2,3);
% plot(Yrx,Yry,'r',my_INT_Ykx(:,100),my_INT_Yky(:,100),'k--',DILC_INT_Ykx(:,100),DILC_INT_Yky(:,100),'b:','LineWidth',2);
% legend("参考输出","提出方法的输出","对比方法的输出");
% xlabel("第100次迭代");
% ylabel("速度");
% subplot(2,2,4);
% plot(Yrx,Yry,'r',my_INT_Ykx(:,200),my_INT_Yky(:,200),'k--',DILC_INT_Ykx(:,200),DILC_INT_Yky(:,200),'b:','LineWidth',2);
% legend("参考输出","提出方法的输出","对比方法的输出");
% xlabel("第200次迭代");
% ylabel("速度");
%%
figure(15);
set(gcf, 'name', '非积分系统圆弧输出');
subplot(2,2,1);
plot(Yrx,Yry,'r',my_None_Ykx(:,1),my_None_Yky(:,1),'b:',DILC_None_Ykx(:,1),DILC_None_Yky(:,1),'k--','LineWidth',2);
legend("target","real 1","对比");
subplot(2,2,2);
plot(Yrx,Yry,'r',my_None_Ykx(:,10),my_None_Yky(:,10),'b:',DILC_None_Ykx(:,10),DILC_None_Yky(:,10),'k--','LineWidth',2);
legend("target","real 10","对比");
subplot(2,2,3);
plot(Yrx,Yry,'r',my_None_Ykx(:,20),my_None_Yky(:,20),'b:',DILC_None_Ykx(:,20),DILC_None_Yky(:,20),'k--','LineWidth',2);
legend("target","real 30","对比");
subplot(2,2,4);
plot(Yrx,Yry,'r',my_None_Ykx(:,30),my_None_Yky(:,30),'b:',DILC_None_Ykx(:,30),DILC_None_Yky(:,30),'k--','LineWidth',2);
legend("target","real 50","对比");

% %%
% figure(16);
% set(gcf, 'name', '积分系统圆弧输出');
% subplot(2,2,1);
% plot(DILC_INT_Ykx(:,1),DILC_INT_Yky(:,1),'k:',Yrx,Yry,'LineWidth',2);
% subplot(2,2,2);
% plot(DILC_INT_Ykx(:,100),DILC_INT_Yky(:,100),'k:',Yrx,Yry,'LineWidth',2);
% subplot(2,2,3);
% plot(DILC_INT_Ykx(:,300),DILC_INT_Yky(:,300),'k:',Yrx,Yry,'LineWidth',2);
% subplot(2,2,4);
% plot(DILC_INT_Ykx(:,500),DILC_INT_Yky(:,500),'k:',Yrx,Yry,'LineWidth',2);