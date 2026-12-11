%% VE_CSV_PI_PD_V6.m
% Ban dung lai phan ve do thi theo V5, tu cot du lieu CSV cua AGV.
% Khong thay doi du lieu, khong loc tron, khong ve van toc dat.
% Nhan Run, chon CSV. Tu dong luu 5 hinh PNG trong cung thu muc.
clear; clc; close all;

[fileName, folderName] = uigetfile('*.csv', 'Chọn file CSV thực nghiệm');
if isequal(fileName,0), return; end
csvFile = fullfile(folderName,fileName);
T = readtable(csvFile,'VariableNamingRule','preserve');
if isempty(T), error('CSV không có dữ liệu.'); end

%% 1. Doc thoi gian va sai so bam line
[t,hasTs] = readNum(T,{'t_s'});
if ~hasTs
    t = requiredNum(T,{'t_ms'})/1000;
end
if any(~isfinite(t)) || any(diff(t)<0)
    error('Timestamp không hợp lệ hoặc không tăng theo thời gian.');
end
t = t-t(1);

[e2,hasE2] = readNum(T,{'e_pd_mm','e2_mm'});
if ~hasE2
    e2 = requiredNum(T,{'e_pd_cmm'})/100;
end
% Chi hien thi sai so tai cac mau tracking hop le neu CSV co co trang thai.
[valid,hasValid] = readNum(T,{'tracking_valid'});
if hasValid
    e2(valid~=1) = NaN;
end

%% 2. Van toc do hai banh (m/s)
D = 0.065;                  % Duong kinh banh xe (m)
b = 0.180;                  % Khoang cach hai banh (m)
[dCol,hasD] = readNum(T,{'wheel_diameter_m'});
[bCol,hasB] = readNum(T,{'track_width_m'});
if hasD && any(isfinite(dCol)&dCol>0)
    D = median(dCol(isfinite(dCol)&dCol>0));
end
if hasB && any(isfinite(bCol)&bCol>0)
    b = median(bCol(isfinite(bCol)&bCol>0));
end

[vL,hasVL] = readNum(T,{'v_l_meas_mps'});
[vR,hasVR] = readNum(T,{'v_r_meas_mps'});
if ~hasVL
    [rpmL,hasRPM] = readNum(T,{'meas_l_rpm','rpmL_meas'});
    if ~hasRPM, rpmL = requiredNum(T,{'meas_l_drpm'})/10; end
    vL = pi*D*rpmL/60;
end
if ~hasVR
    [rpmR,hasRPM] = readNum(T,{'meas_r_rpm','rpmR_meas'});
    if ~hasRPM, rpmR = requiredNum(T,{'meas_r_drpm'})/10; end
    vR = pi*D*rpmR/60;
end

%% 3. Van toc goc do cua than xe (rad/s)
% Uu tien cot omega_meas_radps, khong dung omega_radps/omega_pd_radps
% (co the la lenh dat). Neu CSV cu khong co cot do, suy tu encoder.
[omega,hasOmega] = readNum(T,{'omega_meas_radps'});
if ~hasOmega
    omega = (vR-vL)/b;
end

%% 4. Cac do thi
blue = [0.04 0.29 0.67];
orange = [0.85 0.32 0.07];
fig = gobjects(5,1);
ax = gobjects(5,1);

[fig(1),ax(1)] = newPlot('Sai số bám line','e_2 (mm)',t);
hold(ax(1),'on');
plot(ax(1),t,e2,'Color',blue,'LineWidth',1.25,'DisplayName','Sai số e_2');
yline(ax(1),0,'-','Color',[.65 .65 .65],'HandleVisibility','off');
yline(ax(1),3,'--','+3 mm','Color',[.65 .22 .18], ...
    'LabelHorizontalAlignment','right','HandleVisibility','off');
yline(ax(1),-3,'--','-3 mm','Color',[.65 .22 .18], ...
    'LabelHorizontalAlignment','right','HandleVisibility','off');
legend(ax(1),'show','Location','best','Box','on');
hold(ax(1),'off');

[fig(2),ax(2)] = newPlot('Vận tốc bánh trái','Vận tốc (m/s)',t);
plot(ax(2),t,vL,'Color',blue,'LineWidth',1.2,'DisplayName','Đo');
legend(ax(2),'show','Location','northeast');

[fig(3),ax(3)] = newPlot('Vận tốc bánh phải','Vận tốc (m/s)',t);
plot(ax(3),t,vR,'Color',blue,'LineWidth',1.2,'DisplayName','Đo');
legend(ax(3),'show','Location','northeast');

[fig(4),ax(4)] = newPlot('Vận tốc hai bánh','Vận tốc (m/s)',t);
hold(ax(4),'on');
plot(ax(4),t,vL,'Color',blue,'LineWidth',1.2,'DisplayName','Bánh trái');
plot(ax(4),t,vR,'Color',orange,'LineWidth',1.2,'DisplayName','Bánh phải');
legend(ax(4),'show','Location','northeast');
hold(ax(4),'off');

[fig(5),ax(5)] = newPlot('Vận tốc góc của xe','\omega (rad/s)',t);
plot(ax(5),t,omega,'Color',blue,'LineWidth',1.2,'DisplayName','Vận tốc góc đo');
yline(ax(5),0,'-','Color',[.65 .65 .65],'HandleVisibility','off');
legend(ax(5),'show','Location','northeast');

% Moi hinh cung truc thoi gian, khong cat bo khoang dung va cho hang.
linkaxes(ax,'x');
if t(end)>0, xlim(ax(1),[0,t(end)]); end

%% 5. Tu dong luu 5 hinh
[~,baseName] = fileparts(fileName);
outDir = fullfile(folderName,[baseName '_Do_thi']);
if ~isfolder(outDir), mkdir(outDir); end
names = {'01_Sai_so_e2','02_Van_toc_banh_trai','03_Van_toc_banh_phai', ...
         '04_Van_toc_hai_banh','05_Van_toc_goc'};
for k=1:numel(fig)
    drawnow;
    exportgraphics(ax(k),fullfile(outDir,[names{k} '.png']), ...
        'Resolution',300,'BackgroundColor','white');
end
fprintf('Đã lưu 5 hình PNG tại:\n%s\n',outDir);

% Nut phong gan tren hinh e2: chi thay doi truc tung, giu nguyen truc x.
% Them nut sau khi xuat anh, de anh bao cao khong co nut.
uicontrol(fig(1),'Style','pushbutton','String','Phóng ±3 mm', ...
    'Units','normalized','Position',[.68 .94 .15 .045], ...
    'Callback',@(~,~) ylim(ax(1),[-3 3]));
uicontrol(fig(1),'Style','pushbutton','String','Toàn bộ', ...
    'Units','normalized','Position',[.84 .94 .13 .045], ...
    'Callback',@(~,~) ylim(ax(1),'auto'));

%% Cac ham cuc bo
function [x,found] = readNum(T,names)
    x = []; found = false;
    for i=1:numel(names)
        if ismember(names{i},T.Properties.VariableNames)
            raw = T.(names{i});
            if isnumeric(raw) || islogical(raw)
                x = double(raw(:));
            else
                x = str2double(string(raw(:)));
            end
            found = true;
            return;
        end
    end
end

function x = requiredNum(T,names)
    [x,found] = readNum(T,names);
    if ~found
        error('CSV thiếu cột cần thiết: %s',strjoin(names,', '));
    end
end

function [f,a] = newPlot(plotTitle,yLabel,t)
    f = figure('Name',plotTitle,'NumberTitle','off','Color','w', ...
        'Position',[100 100 1100 620]);
    a = axes(f,'FontName','Arial','FontSize',11,'Box','on', ...
        'LineWidth',0.8,'Color','w');
    hold(a,'on');
    grid(a,'on');
    a.GridAlpha = 0.16;
    title(a,plotTitle,'FontWeight','bold');
    xlabel(a,'Thời gian từ đầu CSV (s)');
    ylabel(a,yLabel,'Interpreter','tex');
    if t(end)>0, xlim(a,[0,t(end)]); end
end
