
%鲸鱼优化算法
function [Leader_score,Leader_pos,Convergence_curve]=IWOA(SearchAgents_no,Max_iter,lb,ub,dim,fobj, MS,BS ,clockskew_std, tdoa_std)

% 初始化领导者的位置向量和得分
Leader_pos=zeros(1,dim);
Leader_score=inf;
%初始化搜索代理的位置
Positions=initialization(SearchAgents_no,dim,ub,lb);
Convergence_curve=zeros(1,Max_iter);
t=0;%循环计数器
q=0.15;
visual=ub;
for i=1:size(Positions,1)
    gscore(i)=inf;
end
%主循环
while t<Max_iter
    for i=1:size(Positions,1)
         %返回超出搜索空间边界的搜索代理
        for j=1:dim
        Flag4ub=Positions(i,j)>ub(j);
        Flag4lb=Positions(i,j)<lb(j);
        Positions(i,j)=(Positions(i,j).*(~(Flag4ub+Flag4lb)))+ub(j).*Flag4ub+lb(j).*Flag4lb;
        end
                % 计算每个搜索代理的目标函数
        fitness=fobj(BS,MS,Positions(i,:), clockskew_std, tdoa_std);
                % 更新领导者
        if fitness<gscore(i)
             gscore(i)=fitness;
             gBest(i,:)=Positions(i,:);
        end
        if fitness<Leader_score % 将此更改为 > 用于最大化问题
            Leader_score=fitness; % 更新 alpha
            Leader_pos=Positions(i,:);
        end
        
    end
    b=(1-t/Max_iter)^2;
    a=2*b; % a decreases linearly fron 2 to 0 in Eq. (2.3)  
    visual= (2*rand-1)*a*visual;    
    % Update the Position of search agents 
    for i=1:size(Positions,1)
        r1=rand(); % r1 是在 [0,1]的随机数
        r2=rand(); % r2 是在 [0,1]的随机数
        A=2*a*r1-a;  % 公式
        C=2*r2-1;      %公式  
        C2=C*(2-a);
        C1=C*a;
        for j=1:size(Positions,2)
                if abs(A)>=1
                    
                    D=C1*gBest(i,j)-Positions(i,j);           
                Positions(i,j)=b*gBest(i,j)-A*D+(1-b)*Leader_pos(j);


                elseif abs(A)>q

                    D_Leader=C2*Leader_pos(j)-Positions(i,j);
                    Positions(i,j)=(1-b)*Leader_pos(j)-A*D_Leader+b*gBest(i,j);    
                   
                else
                     Positions(i,j)=Leader_pos(j)+visual(j);   
                       
                end


        end        
        end              
    t=t+1;
    Convergence_curve(t)=Leader_score;   
end
end
function Positions=initialization(SearchAgents_no,dim,ub,lb)
Positions=zeros(SearchAgents_no,dim);
    for i=1:dim
        ub_i=ub(i);
        lb_i=lb(i);
        Positions(:,i)=rand(SearchAgents_no,1).*(ub_i-lb_i)+lb_i;
    end
end