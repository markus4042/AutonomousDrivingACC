function results = compareACC
% 比较有无速度阻尼时的车距和车速。请在模型所在目录运行。
mdl = 'AutonomousDrivingACC';
drag = [0.05 0];
figure('Name','跟车响应','Color','w');
tiledlayout(2,1);
axGap = nexttile;
axSpeed = nexttile;
hold(axGap,'on');
hold(axSpeed,'on');

for k = 1:numel(drag)
    in = Simulink.SimulationInput(mdl);
    in = in.setVariable('DragCoeff',drag(k),'Workspace',mdl);
    in = in.setModelParameter('SaveState','on','StateSaveName','xout', ...
        'SaveFormat','Dataset','MaxStep','0.05');
    out = sim(in);
    lead = stateTrace(out.xout,'LeadPosition');
    ego = stateTrace(out.xout,'EgoPosition');
    speed = stateTrace(out.xout,'EgoSpeed');
    gap = lead.Data(:) - ego.Data(:);
    tag = sprintf('阻尼系数 %.2f s^{-1}',drag(k));
    plot(axGap,lead.Time,gap,'LineWidth',1.6,'DisplayName',tag);
    plot(axSpeed,speed.Time,speed.Data(:),'LineWidth',1.6,'DisplayName',tag);
    values(k,:) = [drag(k),max(gap),gap(end),max(speed.Data(:)),speed.Data(end)];
end

ws = get_param(mdl,'ModelWorkspace');
yline(axGap,getVariable(ws,'DesiredGap_m'),'--','期望车距','HandleVisibility','off');
yline(axSpeed,getVariable(ws,'LeadSpeed_mps'),'--','前车速度','HandleVisibility','off');
ylabel(axGap,'车距 (m)');
ylabel(axSpeed,'本车速度 (m/s)');
xlabel(axSpeed,'时间 (s)');
grid(axGap,'on');
grid(axSpeed,'on');
linkaxes([axGap axSpeed],'x');
legend(axGap,'Location','northeast');
results = array2table(values,'VariableNames', ...
    {'DragCoeff','MaxGap_m','FinalGap_m','MaxSpeed_mps','FinalSpeed_mps'});
end

function trace = stateTrace(states,name)
for n = 1:states.numElements
    item = states.getElement(n);
    if endsWith(item.BlockPath.getBlock(1),['/' name])
        trace = item.Values;
        return
    end
end
error('找不到积分器 %s 的状态记录。',name);
end
