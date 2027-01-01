function [fig,videoFile] = showThreeRobots(caseNumber,recordVideo,showWindow)
% Replay synchronized TD3, DDPG and planned IK from the verified MATLAB trials.
% showThreeRobots                 % play case 15
% showThreeRobots(15,true)        % play and save an MP4
% showThreeRobots(15,true,false)  % record without opening a window
arguments
    caseNumber (1,1) double {mustBeInteger,mustBePositive,mustBeLessThanOrEqual(caseNumber,30)} = 15
    recordVideo (1,1) logical = false
    showWindow (1,1) logical = true
end
root = fileparts(fileparts(mfilename('fullpath')));
folder = fullfile(root,'progress 4');
s = load(fullfile(folder,'evidence','holdout_731482619','planned_ik','comparison.mat'));
task = s.cases(caseNumber);
dt = s.cfg.dt;
n = s.cfg.maxSteps;
t = (1:n)'*dt;
target = task.targetStart(:).' + t*task.targetVelocity(:).';
robot = loadrobot('frankaEmikaPanda','DataFormat','row');
names = ["TD3","DDPG","IK"];
labels = ["TD3","DDPG","IK + Motion Planner"];
q = repmat(task.q,n,1,3);
err = zeros(n,3);
for i=1:3
    row = s.caseTable(s.caseTable.Controller==names(i) & s.caseTable.Case==caseNumber,:);
    tr = s.traces{i,caseNumber};
    assert(height(row)==1 && row.Steps==n && row.ValidMotionSteps==n && ...
        isequal(size(tr.appliedActions),[n 7]),'Replay requires three complete trials.');
    q(:,1:7,i) = task.q(1:7)+cumsum(tr.appliedActions,1);
    err(:,i) = 1000*tr.trackingErrors(:);
    for k=1:n
        T = getTransform(robot,q(k,:,i),'panda_hand');
        assert(abs(1000*norm(T(1:3,4)-target(k,:).')-err(k,i))<1e-5, ...
            'Saved error and replay pose differ at step %d.',k);
    end
end
assert(max(abs(q(:,:,3)-s.traces{3,caseNumber}.plan.q(2:end,:)),[],'all')<1e-9);
videoFile = "";
navy = [0.048 0.105 0.178]; pale = [0.94 0.96 0.98];
accent = [0.06 0.38 0.76; 0.57 0.23 0.75; 0.0 0.46 0.39];
red = [0.93 0.19 0.09];
fig = figure('Visible','off','Name','Franka Panda  |  Shared target replay', ...
    'NumberTitle','off','MenuBar','none','ToolBar','none','Color',navy, ...
    'Units','pixels','Position',[50 55 1280 720],'Resize','off','WindowStyle','normal');
theme(fig,'light'); fig.Color=navy;
label(fig,[.023 .907 .68 .078],'FRANKA PANDA   /   Moving-target tracking',19,'left','bold',[1 1 1]);
clockLabel = label(fig,[.68 .907 .296 .078],'',17,'right','bold',[1 1 1]);
label(fig,[.023 .851 .58 .059],sprintf('CASE %02d    /    %.2f mm/s    /    20 mm tolerance', ...
    caseNumber,1000*norm(task.targetVelocity)),12,'left','normal',[.78 .85 .93]);
label(fig,[.55 .851 .426 .059],'Red ring  =  shared target     /     Dotted line  =  path',11,'right','normal',[1 .85 .79]);
ax=gobjects(1,3);
trail=gobjects(1,3);
ring=gobjects(1,3);
dot=gobjects(1,3);
value=gobjects(1,3);
for i=1:3
    left = .016+(i-1)*.325;
    panel = uipanel(fig,'Units','normalized','Position',[left .245 .317 .505], ...
        'BorderType','none','BackgroundColor',pale);
    ax(i) = axes(panel,'Units','normalized','Position',[.015 .015 .97 .97]);
    show(robot,task.q,'Parent',ax(i),'Frames','off','PreservePlot',false,'FastUpdate',true);
    hold(ax(i),'on');
    axis(ax(i),'equal'); axis(ax(i),'vis3d');
    view(ax(i),-32,16);
    axis(ax(i),[-.39 .66 -.39 .39 -.045 .86]);
    ax(i).Color=pale; ax(i).XTick=[]; ax(i).YTick=[]; ax(i).ZTick=[];
    ax(i).XColor='none';ax(i).YColor='none';ax(i).ZColor='none';
    grid(ax(i),'off'); ax(i).Clipping='on';
    ax(i).Toolbar.Visible='off';
    ax(i).Visible='off';
    set(findall(ax(i),'Type','line'),'Visible','off');
    set(findall(ax(i),'Type','text'),'Visible','off');
    ax(i).SortMethod='depth';
    delete(findall(ax(i),'Type','light'));
    material(ax(i),'dull');
    patches=findall(ax(i),'Type','patch');
    for j=1:numel(patches)
        part=patches(j);
        if isnumeric(part.FaceColor) && mean(part.FaceColor)<0.22
            part.FaceColor=[.14 .18 .24];
        end
        part.AmbientStrength=0.54;
        part.DiffuseStrength=0.65;
        part.SpecularStrength=0.12;
        part.FaceLighting='gouraud';
    end
    camlight(ax(i),'headlight');
    camlight(ax(i),65,30);
    % Move guides toward the camera along the orthographic viewing ray.
    % This preserves their projected location even when the hand occludes them.
    ray=ax(i).CameraPosition-ax(i).CameraTarget;
    offset=0.56*ray/norm(ray);
    guide=target+offset;
    [xx,yy] = meshgrid(-.32:.08:.56,-.32:.08:.32);
    mesh(ax(i),xx,yy,zeros(size(xx))-.002,'EdgeColor',[.78 .83 .88], ...
         'FaceColor',pale,'LineWidth',.35);
    % Draw target guides above the meshes so the wrist never hides the target.
    path = [task.targetStart(:).'; target(end,:)]+offset;
    plot3(ax(i),path(:,1),path(:,2),path(:,3),':','Color',red,'LineWidth',2.3,'Clipping','off');
    trail(i)=plot3(ax(i),nan,nan,nan,'Color',accent(i,:),'LineWidth',2.3);
    ring(i)=plot3(ax(i),nan,nan,nan,'o','Color',red,'MarkerSize',15,'LineWidth',2.4);
    dot(i)=plot3(ax(i),nan,nan,nan,'.','Color',red,'MarkerSize',13);
    set([trail(i) ring(i) dot(i)],'Clipping','off');
    h=label(fig,[left .75 .317 .083],labels(i),16,'center','bold',[1 1 1]);
    h.BackgroundColor=accent(i,:);
    h=label(fig,[left .18 .317 .071],'HAND-TO-TARGET ERROR',10,'center','bold',[.31 .4 .48]);
    h.BackgroundColor=pale;
    value(i)=label(fig,[left .1 .317 .087],'',17,'center','bold',accent(i,:));
    value(i).BackgroundColor=pale;
end
track=annotation(fig,'rectangle',[.016 .055 .967 .011],'FaceColor',[.21 .31 .41],'EdgeColor','none');
bar=annotation(fig,'rectangle',track.Position,'FaceColor',[.16 .85 .74],'EdgeColor','none');
drawnow;
if showWindow, fig.Visible='on'; drawnow; end
if recordVideo
    videoFile=fullfile(string(folder),sprintf('Franka_comparison_case_%02d.mp4',caseNumber));
    if isfile(videoFile)
        videoFile=fullfile(string(folder),sprintf('Franka_comparison_case_%02d_%s.mp4', ...
            caseNumber,char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
    end
    writer=VideoWriter(char(videoFile),'MPEG-4');
    writer.FrameRate=1/dt;
    writer.Quality=96;
    open(writer);
    guard=onCleanup(@() close(writer));
end
fprintf('Rendering case %d, %d frames, %.2f seconds.\n',caseNumber,n,n*dt);
timer=tic;
k=1;
while k<=n
    if ~isgraphics(fig)
        if recordVideo, warning('Recording stopped before the final sample.'); end
        return
    end
    for i=1:3
        show(robot,q(k,:,i),'Parent',ax(i),'Frames','off','PreservePlot',false,'FastUpdate',true);
        set(trail(i),'XData',guide(1:k,1),'YData',guide(1:k,2),'ZData',guide(1:k,3));
        set([ring(i),dot(i)],'XData',guide(k,1),'YData',guide(k,2),'ZData',guide(k,3));
        value(i).String=sprintf('%.6f mm',err(k,i));
    end
    clockLabel.String=sprintf('%05.2f  /  %.2f s',t(k),t(end));
    bar.Position=[.016 .055 .967*k/n .011];
    drawnow;
    if recordVideo
        frame=getframe(fig);
        rgb=frame.cdata;
        % Hide any global axis glyph that MATLAB draws below the progress bar.
        rgb(round(.965*size(rgb,1)):end,:,:)=repmat(reshape(uint8(255*navy),1,1,3), ...
            size(rgb,1)-round(.965*size(rgb,1))+1,size(rgb,2),1);
        writeVideo(writer,rgb(1:2*floor(end/2),1:2*floor(end/2),:));
    elseif showWindow
        pause(max(0,t(k)-toc(timer)));
    end
    if k==1 || mod(k,50)==0, fprintf('Frame %d / %d   %.1f s elapsed\n',k,n,toc(timer)); end
    if showWindow && ~recordVideo && k<n
        % Slow displays skip whole synchronized samples, never individual arms.
        if k==1, timer=tic; end
        k=min(n,max(k+1,1+floor(toc(timer)/dt)));
    else
        k=k+1;
    end
end
if recordVideo
    clear guard
    fprintf('Saved %s\n',videoFile);
end
if ~showWindow, close(fig); fig=[]; end
end

function h=label(f,pos,str,sz,align,weight,col)
h=annotation(f,'textbox',pos,'String',str,'Interpreter','none','FontName','Arial', ...
    'FontSize',sz,'FontWeight',weight,'HorizontalAlignment',align,'VerticalAlignment','middle', ...
    'Color',col,'EdgeColor','none','Margin',1,'FitBoxToText','off');
end
