function run_dm6248(port,workerDir,workerPort)
% RUN_DM6248("sim") runs the two simulations without opening a serial port.
% RUN_DM6248("COM7") runs the fixed hardware demo with a separate simulator.
arguments
    port (1,1) string
    workerDir (1,1) string = ""
    workerPort (1,1) string = ""
end
root = fileparts(mfilename('fullpath'));
duration = 15;
if port=="simulation-worker" && strlength(workerDir)>0
    runWorker(root,workerDir,duration);
    return
end
if port=="acquisition-worker" && strlength(workerDir)>0
    captureDemo(workerPort,workerDir,duration);
    return
end
offline = strcmpi(port,"sim");
assert(strlength(workerDir)==0 && strlength(workerPort)==0 && ...
    (offline || ~isempty(regexpi(port,'^COM[1-9]\d*$','once'))), ...
    'Specify "sim" or a Windows serial port such as "COM7".');
outDir = fullfile(root,'results',char(datetime('now','Format','yyyyMMdd-HHmmss-SSS')));
mkdir(outDir);
viewer = openMotorView(root);
realPid = [];
realSmc = [];
if offline
    [pid,smc] = simulatePair(root,duration);
    saveSimulation(pid,outDir,'PID');
    saveSimulation(smc,outDir,'SMC');
    playMotor(viewer,pid,"PID");
    playMotor(viewer,smc,"Super-twisting SMC");
else
    try
        worker = startWorker(root,outDir);
        stopWorker = onCleanup(@()cancelWorker(outDir));
        waitForFile(worker,outDir,'worker.ready',180);
        acquisition = startWorker(root,outDir,port);
        waitForFile(acquisition,outDir,'acquisition.ready',180);
        waitHardware(acquisition,worker,outDir,viewer);
        measuredPid = readtable(fullfile(outDir,'PID_measured.csv'));
        measuredSmc = readtable(fullfile(outDir,'SMC_measured.csv'));
        waitForFile(worker,outDir,'SMC_sim.csv',180);
        pid = readtable(fullfile(outDir,'PID_sim.csv'));
        smc = readtable(fullfile(outDir,'SMC_sim.csv'));
        realPid = alignRun(measuredPid,pid,outDir,'PID');
        realSmc = alignRun(measuredSmc,smc,outDir,'SMC');
        waitForFile(worker,outDir,'worker.done',20);
        clear stopWorker
        for marker = ["worker.ready","PID.go","SMC.go","worker.done","worker.cancel","acquisition.ready","acquisition.done","PID.live","SMC.live"]
            path = fullfile(outDir,marker);
            if isfile(path), delete(path); end
        end
    catch err
        fprintf(2,'Partial data saved to %s\n',outDir);
        rethrow(err);
    end
end
presentResults(outDir,pid,smc,realPid,realSmc);
end

function [pid,smc] = simulatePair(root,duration)
[model,modelCleanup,folderCleanup] = loadDemoModel(root); %#ok<ASGLU>
pid = simulateOne(model,duration,1);
smc = simulateOne(model,duration,2);
end

function [model,modelCleanup,folderCleanup] = loadDemoModel(root)
model = 'DM6248_PID_SMC';
modelDir = fullfile(root,'model');
modelPath = fullfile(modelDir,[model '.slx']);
originalFolders = Simulink.fileGenControl('getConfig');
folderCleanup = onCleanup(@()Simulink.fileGenControl('setConfig','config',originalFolders));
Simulink.fileGenControl('set','CacheFolder',modelDir,'createDir',true);
modelCleanup = [];
if bdIsLoaded(model)
    assert(strcmpi(get_param(model,'FileName'),modelPath), ...
        'The open DM6248_PID_SMC is from a different folder.');
    assert(strcmp(get_param(model,'Dirty'),'off'), ...
        'Save or close the edited model before running the final demo.');
else
    load_system(modelPath);
    modelCleanup = onCleanup(@()close_system(model,0));
end
end

function proc = startWorker(root,outDir,port)
exe = fullfile(matlabroot,'bin','matlab.exe');
toLiteral = @(s) strrep(char(s),'''','''''');
if nargin<3
    cmd = sprintf('run_dm6248(''simulation-worker'',''%s'')',toLiteral(outDir));
    logName = 'simulation_worker.log';
else
    cmd = sprintf('run_dm6248(''acquisition-worker'',''%s'',''%s'')', ...
        toLiteral(outDir),toLiteral(port));
    logName = 'acquisition_worker.log';
end
info = System.Diagnostics.ProcessStartInfo;
info.FileName = exe;
info.WorkingDirectory = root;
info.Arguments = sprintf('-wait -logfile "%s" -batch "%s"', ...
    fullfile(outDir,logName),cmd);
info.UseShellExecute = false;
info.CreateNoWindow = true;
proc = System.Diagnostics.Process.Start(info);
assert(~isempty(proc),'Could not start the Simulink worker.');
end

function runWorker(root,outDir,duration)
assert(isfolder(outDir),'Worker output directory is missing.');
[model,modelCleanup,folderCleanup] = loadDemoModel(root); %#ok<ASGLU>
simulateOne(model,.02,1);
simulateOne(model,.02,2);
writeMarker(outDir,'worker.ready');
tags = {'PID','SMC'};
for mode = 1:2
    timer = tic;
    while ~isfile(fullfile(outDir,[tags{mode} '.go']))
        if isfile(fullfile(outDir,'worker.cancel')), return; end
        assert(toc(timer)<210,'Timed out waiting for %s start.',tags{mode});
        pause(.025);
    end
    if isfile(fullfile(outDir,'worker.cancel')), return; end
    fprintf('Simulation started: %s\n',tags{mode});
    saveSimulation(simulateOne(model,duration,mode),outDir,tags{mode});
end
writeMarker(outDir,'worker.done');
end

function waitForFile(proc,outDir,name,timeout)
timer = tic;
while ~isfile(fullfile(outDir,name))
    assert(~proc.HasExited && toc(timer)<timeout, ...
        'A worker did not produce %s. See the simulation or acquisition worker log.',name);
    pause(.045);
end
end

function writeMarker(outDir,name)
f = fopen(fullfile(outDir,name),'w');
assert(f>=0,'Cannot signal the Simulink worker: %s',name);
fclose(f);
end

function cancelWorker(outDir)
f = fopen(fullfile(outDir,'worker.cancel'),'w');
if f>=0, fclose(f); end
end

function saveSimulation(data,outDir,tag)
file = fullfile(outDir,[tag '_sim.csv']);
temporary = fullfile(outDir,[tag '_sim_pending.csv']);
writetable(data,temporary);
[ok,message] = movefile(temporary,file,'f');
assert(ok,'Cannot publish simulation CSV: %s',message);
end


function data = simulateOne(model,duration,mode)
in = Simulink.SimulationInput(model);
in = in.setVariable('DemoController',mode,'Workspace',model);
in = in.setModelParameter('StopTime',num2str(duration));
o = sim(in);
t = (0:.01:duration)';
if ~ismember('demo_reference',o.who)
    error('DM6248:ReferenceMissing','The open model lacks the large-angle reference log. Reopen the current DM6248_PID_SMC.slx.');
end
ref = sample(o.demo_reference,t,'previous');
assert(all(isfinite(ref)) && max(abs(ref-demoReference(t)))<.003, ...
    'The model reference differs from the fixed 90 / -90 / 360 degree demo. Motor was not started.');
pos = sample(o.theta,t,'linear');
speed = sample(o.omega,t,'linear');
command = sample(o.demo_command,t,'previous');
assert(all(isfinite([pos;speed;command])),'Simulation produced nonfinite values.');
data = table(t,ref,pos,speed,command);
end

function ref = demoReference(t)
p = @(start) (1-cos(pi*min(max((t-start)/5,0),1)))/2;
ref = pi/2*(p(0)-p(5))+2*pi*p(10);
end

function y = sample(signal,t,method)
[ts,idx] = unique(signal.Time,'last');
y = interp1(ts,signal.Data(idx),t,method);
end

function result = capture(s,mode,outDir,duration)
names = {'PID','SMC'};
tag = names{mode};
raw = fopen(fullfile(outDir,[tag '_uart.txt']),'w');
assert(raw>=0,'Cannot open telemetry log.');
closeLog = onCleanup(@()fclose(raw));
flush(s);
writeline(s,"STOP");
buffer = "";
rx = NaN;
ready = false;
idle = tic;
while toc(idle)<6 && ~ready
    assertActive(outDir);
    [buffer,lines] = pull(s,buffer);
    for line = lines(:)'
        fprintf(raw,'%s\n',line);
        a = decodeLine(line);
        if ~isempty(a) && a(2)==0 && a(11)==0 && a(14)==1000
            ready = isfinite(rx) && rx~=a(5) && abs(a(8))<=0.03e6;
            rx = a(5);
        end
    end
    pause(.01);
end
assert(ready,'No stationary disabled-state CAN feedback before %s.',tag);
assertActive(outDir);
command = "DEMO_V2_"+tag;
writeMarker(outDir,[tag '.go']);
writeline(s,command);
lastSnapshot = tic;
clock = tic;
ping = tic;
data = zeros(ceil((duration+3)*120),15);
count = 0;
finished = false;
while toc(clock)<duration+3 && ~finished
    assertActive(outDir);
    if toc(ping)>.08
        writeline(s,"PING");
        ping = tic;
    end
    [buffer,lines] = pull(s,buffer);
    for line = lines(:)'
        fprintf(raw,'%s\n',line);
        a = decodeLine(line);
        if isempty(a), continue; end
        if a(2)==0 && a(4)~=0
            error('%s stopped with board reason %d.',tag,a(4));
        end
        if a(3)~=mode, continue; end
        if a(2)==2
            count = count+1;
            data(count,:) = a;
        elseif a(2)==0 && count>0
            finished = true;
            break;
        end
    end
    if count>0 && toc(lastSnapshot)>.15
        writeLive(outDir,tag,data(1,:),data(count,:));
        lastSnapshot = tic;
    end
    pause(.008);
end
assert(finished && count>2,'%s did not complete. Check the final firmware and UART log.',tag);
data = data(1:count,:);
result = array2table(data,'VariableNames',{'board_ms','state','mode','stop_reason','rx_count', ...
    'position_rad','reference_rad','speed_rad_s','command_Nm','torque_feedback_Nm', ...
    'fault','mos_C','rotor_C','motor_timeout_ticks','wrap_events'});
result{:,6:10} = result{:,6:10}/1e6;
writetable(result,fullfile(outDir,[tag '_measured.csv']));
gaps = mod(diff(result.board_ms),2^32);
assert(sum(gaps)>=1000*(duration-.20) && all(gaps>0 & gaps<=100), ...
    '%s sample duration or UART continuity failed. Inspect the raw log.',tag);
end

function captureDemo(port,outDir,duration)
assert(~isempty(regexpi(port,'^COM[1-9]\d*$','once')) && isfolder(outDir), ...
    'Invalid acquisition worker inputs.');
serial = serialport(port,115200,'Timeout',.25);
configureTerminator(serial,"LF");
stopCleanup = onCleanup(@()safeStop(serial));
writeMarker(outDir,'acquisition.ready');
fprintf('Acquiring PID on %s.\n',port);
capture(serial,1,outDir,duration);
fprintf('Acquiring SMC on %s.\n',port);
capture(serial,2,outDir,duration);
fprintf('Both hardware runs completed.\n');
clear stopCleanup
writeMarker(outDir,'acquisition.done');
end

function waitHardware(proc,simulator,outDir,viewer)
clock = tic;
tag = 'PID';
trace = table();
last = NaN;
while ~isfile(fullfile(outDir,'acquisition.done'))
    assert(~proc.HasExited && toc(clock)<65, ...
        'Hardware demo stopped. See acquisition_worker.log and UART logs.');
    assert(~simulator.HasExited || isfile(fullfile(outDir,'worker.done')), ...
        'Simulink worker failed. See simulation_worker.log.');
    if isfile(fullfile(outDir,'SMC.live')) && strcmp(tag,'PID')
        tag = 'SMC';
        trace = table();
        last = NaN;
    end
    snapshot = fullfile(outDir,[tag '.live']);
    if isgraphics(viewer.fig) && isfile(snapshot)
        file = fopen(snapshot,'r');
        if file<0, pause(.10); continue; end
        values = fscanf(file,'%f');
        fclose(file);
        if numel(values)==2 && values(1)~=last
            [trace,simAngle] = currentSimulation(trace,outDir,tag,values(1));
            paintMotor(viewer,tag,values(1),simAngle,values(2));
            last = values(1);
        end
    end
    pause(.10);
end
end

function writeLive(outDir,tag,first,last)
file = fopen(fullfile(outDir,[tag '.live']),'w');
if file<0, return; end
elapsed = mod(last(1)-first(1),2^32)/1000;
fprintf(file,'%.4f %.9f\n',elapsed,(last(6)-first(7))/1e6);
fclose(file);
end

function assertActive(outDir)
assert(~isfile(fullfile(outDir,'worker.cancel')),'Demo cancelled by the host.');
end


function safeStop(s)
try
    writeline(s,"STOP");
catch
    % The board heartbeat independently expires when the connection drops.
end
end

function [buffer,lines] = pull(s,buffer)
lines = strings(0,1);
n = s.NumBytesAvailable;
if n==0, return; end
buffer = buffer + string(char(reshape(read(s,n,'uint8'),1,[])));
parts = split(buffer,newline);
buffer = parts(end);
lines = strip(parts(1:end-1));
if strlength(buffer)>4096, buffer = ""; end
end

function a = decodeLine(line)
a = [];
parts = split(line,',');
if numel(parts)==16 && parts(1)=="D"
    values = str2double(parts(2:end))';
    if all(isfinite(values)), a = values; end
end
end

function paired = alignRun(real,simulated,outDir,tag)
t = mod(real.board_ms-real.board_ms(1),2^32)/1000;
ref = real.reference_rad;
% Firmware time zero is not necessarily the first UART sample. Infer it from
% the commanded reference alone, never by minimizing measured position error.
offsets = 0:.001:.25;
offsets = offsets(t(end)+offsets<=simulated.t(end)+.001);
assert(~isempty(offsets),'Board time exceeded the expected trajectory.');
relativeReference = demoReference(t+offsets);
origins = mean(ref-relativeReference,1);
[fit,k] = min(sqrt(mean((ref-relativeReference-origins).^2,1)));
assert(fit<.003,'%s firmware trajectory did not match the shipped reference.',tag);
t = t+offsets(k);
assert(max(t)<=simulated.t(end)+.001,'Board time exceeded the expected trajectory.');
t = min(t,simulated.t(end));
ref = ref-origins(k);
pos = real.position_rad-origins(k);
speed = real.speed_rad_s;
command = real.command_Nm;
paired = table(t,ref,pos,speed,command,real.torque_feedback_Nm, ...
    interp1(simulated.t,simulated.pos,t),interp1(simulated.t,simulated.speed,t), ...
    interp1(simulated.t,simulated.command,t,'previous'), ...
    'VariableNames',{'t','ref','pos','speed','command','feedback_torque', ...
    'sim_pos','sim_speed','sim_command'});
writetable(paired,fullfile(outDir,[tag '_aligned.csv']));
end

function row = score(d,name,real)
e = rad2deg(d.pos-d.ref);
delta = NaN;
deltaSpeed = NaN;
deltaTorque = NaN;
if real
    delta = sqrt(mean(rad2deg(d.pos-d.sim_pos).^2));
    deltaSpeed = sqrt(mean((d.speed-d.sim_speed).^2));
    deltaTorque = sqrt(mean((d.command-d.sim_command).^2));
end
row = table(name,real,sqrt(mean(e.^2)),max(abs(e)),sqrt(mean(d.command.^2)), ...
    sum(abs(diff(d.command)))/(d.t(end)-d.t(1)),delta,deltaSpeed,deltaTorque,...
    'VariableNames',{'controller','measured','tracking_rmse_deg','peak_tracking_error_deg', ...
    'command_rms_Nm','command_variation_Nm_s','model_rmse_deg','model_speed_rmse_rad_s','model_command_rmse_Nm'});
end


function [trace,angle] = currentSimulation(trace,outDir,tag,t)
angle = NaN;
if isempty(trace)
    path = fullfile(outDir,[tag '_sim.csv']);
    if ~isfile(path), return; end
    trace = readtable(path);
end
angle = interp1(trace.t,trace.pos,min(t,trace.t(end)));
end

function presentResults(outDir,pid,smc,realPid,realSmc)
models = {pid,smc};
measured = {realPid,realSmc};
tags = ["PID","SMC"];
scores = [score(pid,tags(1),false);score(smc,tags(2),false)];
segments = [bySegment(pid,tags(1),"Simulation");bySegment(smc,tags(2),"Simulation")];
for k = 1:2
    if isempty(measured{k}), continue; end
    scores = [scores;score(measured{k},tags(k),true)]; %#ok<AGROW>
    segments = [segments;bySegment(measured{k},tags(k),"Measured")]; %#ok<AGROW>
end
writetable(scores,fullfile(outDir,'tracking_metrics.csv'));
writetable(segments,fullfile(outDir,'segment_metrics.csv'));
plotPair(outDir,models,measured,scores,segments);
disp(scores);
fprintf('Results: %s\n',outDir);
end

function rows = bySegment(data,controller,source)
edges = [0 5 10 15.001];
phase = ["+90 deg";"Return";"360 deg"];
tracking_rmse_deg = zeros(3,1);
peak_tracking_error_deg = zeros(3,1);
for k = 1:3
    mask = data.t>=edges(k) & data.t<edges(k+1);
    error = rad2deg(data.pos(mask)-data.ref(mask));
    tracking_rmse_deg(k) = sqrt(mean(error.^2));
    peak_tracking_error_deg(k) = max(abs(error));
end
rows = table(repmat(controller,3,1),repmat(source,3,1),phase, ...
    tracking_rmse_deg,peak_tracking_error_deg, ...
    'VariableNames',{'controller','source','phase','tracking_rmse_deg','peak_tracking_error_deg'});
end

function plotPair(outDir,models,measured,scores,segments)
f = figure('Name','DM6248 | PID vs super-twisting SMC','NumberTitle','off', ...
    'Visible','off','Color','w','Position',[55 40 1450 1000]);
theme(f,'light');
layout = tiledlayout(f,5,2,'TileSpacing','compact','Padding','compact');
if isempty(measured{1})
    title(layout,'DM6248 | PID vs STSMC | 24 V simulation');
else
    title(layout,'DM6248 | PID vs STSMC | 24 V hardware and simulation');
end
names = {'PID','Super-twisting SMC'};
units = {'Position (deg)','Position error (deg)','Speed (rad/s)','Torque (N m)'};
blue = [.07 .34 .66];
orange = [.82 .29 .09];
for row = 1:4
    pair = gobjects(1,2);
    for k = 1:2
        ax = nexttile(layout);
        pair(k) = ax;
        d = models{k};
        a = measured{k};
        hold(ax,'on');
        if row==1
            plot(ax,d.t,rad2deg(d.ref),':','Color',[.25 .25 .25], ...
                'LineWidth',1.3,'DisplayName','Reference');
        end
        plot(ax,d.t,curve(d,row),'--','Color',blue,'LineWidth',1.4,'DisplayName','Simulation');
        if ~isempty(a)
            plot(ax,a.t,curve(a,row),'-','Color',orange,'LineWidth',1.05,'DisplayName','Measured');
            if row==4
                plot(ax,a.t,a.feedback_torque,':','Color',[.28 .47 .35], ...
                    'DisplayName','CAN estimated torque');
            end
        end
        if row==2, yline(ax,0,'Color',[.57 .57 .57],'HandleVisibility','off'); end
        for t = [5 10]
            xline(ax,t,':','Color',[.73 .74 .76],'HandleVisibility','off');
        end
        ylabel(ax,units{row});
        xlim(ax,[0 15]); grid(ax,'on');
        if row==1
            title(ax,names{k}); legend(ax,'Location','northwest','Box','off');
        elseif row==4
            xlabel(ax,'Trajectory time (s)');
            if ~isempty(a), legend(ax,'Location','northwest','Box','off'); end
        end
    end
    linkaxes(pair,'y');
end
metricPanel(nexttile(layout,[1 2]),scores,segments);
exportgraphics(f,fullfile(outDir,'PID_vs_SMC.png'),'BackgroundColor','white','Resolution',185);
set(f,'Visible','on');
figure(f);
drawnow;
end

function x = curve(d,row)
switch row
    case 1, x = rad2deg(d.pos);
    case 2, x = rad2deg(d.pos-d.ref);
    case 3, x = d.speed;
    case 4, x = d.command;
end
end

function metricPanel(ax,scores,segments)
axis(ax,[0 1 0 1]);
axis(ax,'off');
headings = {'Run','+90 RMSE','Return RMSE','360 RMSE','Total RMSE','Peak error','Model vs real'};
cols = [.07 .23 .36 .49 .62 .76 .91];
for k = 1:numel(cols)
    text(ax,cols(k),.92,headings{k},'HorizontalAlignment','center','FontWeight','bold');
end
line(ax,[.02 .98],[.79 .79],'Color',[.78 .81 .85]);
for k = 1:height(scores)
    s = scores(k,:);
    source = "Simulation";
    if s.measured, source = "Measured"; end
    q = segments(segments.controller==s.controller & segments.source==source,:);
    y = .70-(k-1)*.15;
    values = [q.tracking_rmse_deg.' s.tracking_rmse_deg s.peak_tracking_error_deg s.model_rmse_deg];
    text(ax,cols(1),y,s.controller+" "+source,'HorizontalAlignment','center');
    for j = 1:numel(values)
        value = "—";
        if isfinite(values(j)), value = sprintf('%.2f°',values(j)); end
        text(ax,cols(j+1),y,value,'HorizontalAlignment','center');
    end
end
text(ax,.02,.085,'Angle error = output minus reference. Model vs real = position RMSE.', ...
    'Color',[.26 .31 .37],'FontSize',9);
end

function viewState = openMotorView(root)
f = figure('Name','DM6248 | 3D shaft view','NumberTitle','off','Color','w', ...
    'Position',[75 110 675 525]);
theme(f,'light');
ax = axes(f,'Position',[.04 .15 .92 .78]);
hold(ax,'on');
cad = load(fullfile(root,'model','dm6248_cad_mesh.mat'),'vertices','groups');
colors = [.27 .34 .41; .16 .45 .31; .48 .53 .59; .67 .70 .74];
for k = 1:numel(cad.groups)
    patch(ax,'Vertices',cad.vertices,'Faces',cad.groups{k}, ...
        'FaceColor',colors(min(k,4),:),'EdgeColor','none');
end
viewState.fig = f;
viewState.sim = plot3(ax,[0 0],[-3 -3],[0 23],'--','Color',[.08 .53 .89], ...
    'LineWidth',3,'DisplayName','Simulation');
viewState.actual = plot3(ax,[0 0],[-4 -4],[0 23],'-','Color',[.96 .40 .07], ...
    'LineWidth',3,'DisplayName','Measured','Visible','off');
viewState.caption = annotation(f,'textbox',[.05 .035 .90 .10], ...
    'String','Preparing simulation…','HorizontalAlignment','center','EdgeColor','none');
axis(ax,'equal'); axis(ax,'vis3d'); axis(ax,'off');
view(ax,[24 -62 27]);
camlight(ax,'headlight'); lighting(ax,'gouraud');
legend(ax,[viewState.sim viewState.actual],'Location','northeast','AutoUpdate','off');
title(ax,'DM6248 | Output-shaft angle markers');
drawnow;
end

function playMotor(viewState,data,tag)
times = 0:.25:data.t(end);
clock = tic;
for t = times
    if ~isgraphics(viewState.fig), return; end
    pause(max(0,t/5-toc(clock)));
    simAngle = interp1(data.t,data.pos,t);
    paintMotor(viewState,tag,t,simAngle,NaN);
end
end

function paintMotor(viewState,tag,t,simAngle,actualAngle)
if ~isgraphics(viewState.fig), return; end
moveArm(viewState.sim,simAngle);
moveArm(viewState.actual,actualAngle);
label = sprintf('%s    t = %.2f s',char(tag),t);
if isfinite(simAngle), label = sprintf('%s    Sim %.1f°',label,rad2deg(simAngle)); end
if isfinite(actualAngle), label = sprintf('%s    Motor %.1f°',label,rad2deg(actualAngle)); end
viewState.caption.String = label;
drawnow limitrate nocallbacks;
end

function moveArm(arm,angle)
if isfinite(angle)
    set(arm,'XData',[0 23*sin(angle)],'ZData',[0 23*cos(angle)],'Visible','on');
else
    set(arm,'Visible','off');
end
end
