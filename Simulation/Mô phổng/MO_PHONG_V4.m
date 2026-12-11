function KQ = MO_PHONG_V4(hoatHinh, thuMuc)
% MO_PHONG_V4  Nhấn Run và chọn 1 (đỏ) hoặc 2 (xanh).
% KQ = MO_PHONG_V4;               % xem hoạt hình và xuất đồ thị PNG
% KQ = MO_PHONG_V4(false);        % xuất đồ thị ngay
% KQ = MO_PHONG_V4(false, pwd);   % chọn thư mục xuất
% KQ là struct kết quả cho nhánh đã chọn.
% Chỉnh khối lượng xe và hàng trong thong_so().
% MATLAB R2024b/R2025a. Đơn vị nội bộ m, kg, s, rad, RPM và PWM theo %.
if nargin < 1, hoatHinh = true; end
if nargin < 2, thuMuc = fullfile(fileparts(mfilename('fullpath')), 'Hinh_MO_PHONG_V4'); end
chon = strtrim(input('Chọn nhánh (1 = Đỏ, 2 = Xanh): ','s'));
while ~ismember({chon},{'1','2'})
    chon = strtrim(input('Nhập 1 = Đỏ hoặc 2 = Xanh rồi nhấn Enter: ','s'));
end
nhanh = str2double(chon);

tracks = [dung_duong('đỏ',1), dung_duong('xanh',-1)];
tenThuMuc = {'Do','Xanh'};
delete(findall(groot,'Type','figure','Tag','MO_PHONG_V4'));
p = thong_so();
fprintf('Xe %.2f kg | hàng %.2f kg | sau khi nhận %.2f kg\n', ...
    p.massVehicle_kg,p.massCargo_kg,p.massVehicle_kg+p.massCargo_kg);
buoc = thu_buoc(p);
KQ = repmat(struct('thongSo',p,'saBan',[],'tatPD',[],'batPD',[],'buoc',buoc),1,numel(nhanh));

for i = 1:numel(nhanh)
    track = tracks(nhanh(i));
    thuMucNhanh = fullfile(thuMuc,tenThuMuc{nhanh(i)});
    if ~isfolder(thuMucNhanh), mkdir(thuMucNhanh); end
    bat = chay_xe(track,p,true);
    if hoatHinh, hoat_hinh(tracks,bat,p); end
    tat = chay_xe(track,p,false);
    for q = [tat, bat]
        fprintf('%s | PD=%d | %s | t=%.2f s | max |e2|=%.3f mm | lệch đích=%.3f mm\n', ...
            q.mau,q.dungPD,trang_thai(q),q.t(end),q.maxError_mm,q.endError_mm);
        if q.completed
            fprintf('  Qua cua: max |e2|=%.3f mm | chờ hàng %.2f s | bắt đầu dừng đích %.2f s\n', ...
                q.maxCurveError_mm,q.t(q.release)-q.t(q.loadStop),q.t(q.endStop));
        end
    end
    KQ(i).saBan = track;
    KQ(i).tatPD = tat;
    KQ(i).batPD = bat;
    ve_bao_cao(bat,p,thuMucNhanh);
    fprintf('Ảnh đã lưu trong %s\n',thuMucNhanh);
end
end

function p = thong_so()
p.Ts = 0.010;               % s, chu ky dieu khien
p.b = 0.180;                % m, khoang cach tam hai banh chu dong
p.rWheel = 0.0325;          % m, ban kinh banh
p.d = 0.068;                % m, khoang cach tu truc banh M den day cam bien C
p.lineWidth = 0.026;        % m
p.sensorSpan = 4 * 0.014;   % m, tu tam mat ngoai cung trai den phai
p.vCruise = 0.30;           % m/s, cung muc thiet ke PD trong bao cao
p.vMin = 0.10;              % m/s, yeu cau khi chay on dinh
p.waitLoad = 3.6;           % s, thoi gian cho nap hang gia lap
% Giả định xe rỗng 3 kg ứng với mô hình động cơ quy chiếu.
% Tải chỉ làm đổi hằng số thời gian, hệ số khuếch đại xác lập giữ nguyên.
p.massReference_kg = 3.0;
p.massVehicle_kg = 3.0;
p.massCargo_kg = 2.0;
p.e2Band_mm = 2;            % Mốc tham chiếu trên đồ thị sai số

p.initialOffset = 0.002;    % m, lech ngang ban dau de thu kha nang hoi tu

p.stopGain = 2.4;           % 1/s, giam v dat theo khoang cach con lai
p.stopGate = 0.0025;        % m, dieu kien vi tri de chuyen sang phanh
p.stopSpeed = 0.005;        % m/s, dieu kien toc do khi chuyen sang phanh
p.stopWait = 1.0;           % s, quan sat xe sau lenh phanh cuoi
p.maxTime = 45;             % s moi nhanh

% Nguon: dieu khien PI+PD.pdf, muc 5.5, Bang 6.3 va muc 6.3.7.
% Thu tu moi cap gia tri: [trai, phai]. PWM 0..100, toc do tinh bang RPM.
% Mo hinh nhan dang khong tai. G(s) = motorNum / (s + motorPole).
p.motorNum = [23.82, 25.94];
p.motorPole = [7.555, 7.701];
p.kpPI = [0.355, 0.320];
p.kiPI = [3.317, 3.046];
p.kpPD = 326.708;           % (rad/s)/m
p.kdPD = 58.263;            % (rad/s)/(m/s)
p.pwmMax = 100;

end

function track = dung_duong(mau, nhanh)
% Gốc tại điểm Bắt đầu của XE_THEO_MAU. Hai cung R800 nối bởi tiếp tuyến 45°.
rU = .5; rS = .8; a = pi/4;
cx1 = -2.0 + rS/tan(5*pi/8);
cx2 = -1.5 + rS/tan(3*pi/8);
dx = rS*sin(a); dy = rS*(1-cos(a));
xien = hypot(cx2-cx1-2*dx, .5-2*dy);
segments = [2.5,0; pi*rU,-1/rU; cx1+2.5,0; rS*a,nhanh/rS; ...
            xien,0; rS*a,-nhanh/rS; -cx2,0];
track.mau = mau;
track.sLoad = 2.0;
track.cuts = [0; cumsum(segments(:, 1))];
track.sEnd = track.cuts(end);
track.curvature = segments(:, 2);
track.s = (0:ceil(track.sEnd/0.001)).' * 0.001;
track.s(end) = track.sEnd;
track.ds = 0.001;
track.xy = zeros(numel(track.s), 2);
track.theta = zeros(size(track.s));

point = [0, 0];
heading = pi;
for i = 1:size(segments, 1)
    at = track.s >= track.cuts(i) & track.s <= track.cuts(i+1);
    s = track.s(at) - track.cuts(i);
    [track.xy(at, :), track.theta(at)] = cung(point, heading, segments(i, 2), s);
    [point, heading] = cung(point, heading, segments(i, 2), segments(i, 1));
end
track.finish = point;
track.loadPoint = [-2, 0];
end

function [xy, theta] = cung(origin, theta0, kappa, s)
theta = theta0 + kappa*s;
if kappa == 0
    xy = origin + s*[cos(theta0), sin(theta0)];
else
    xy = origin + [sin(theta)-sin(theta0), cos(theta0)-cos(theta)]/kappa;
end
end

function q = chay_xe(track, p, dungPD)
% 1: chay den vach tai, 2: cho hang, 3: giao theo mau, 4: phanh cuoi.
t = (0:floor(p.maxTime/p.Ts)).' * p.Ts;
n = numel(t);
M = zeros(n, 2);
C = zeros(n, 2);
theta = zeros(n, 1);
linePoint = zeros(n, 2);
e2 = zeros(n, 1);
v = zeros(n, 1);
omega = zeros(n, 1);
vRef = zeros(n, 1);
omegaRef = zeros(n, 1);
rpm = zeros(n, 2);
rpmRef = zeros(n, 2);
pwm = zeros(n, 2);
s = zeros(n, 1);
phase = ones(n, 1);
mass_kg = zeros(n, 1);
cruise = false(n, 1);

theta(1) = pi;
M(1, :) = track.xy(1, :) + [p.d, -p.initialOffset];
state = 1;
stateStart = 0;
loadStop = NaN;
release = NaN;
endStop = NaN;
lostLine = false;
integralPWM = [0, 0];
prevError = NaN;
sPrev = 0;
rpmToMS = 2*pi*p.rWheel/60;
% Hàng được tính vào khối lượng xe kể từ lúc kết thúc chờ tại trạm.
massByPhase = [p.massVehicle_kg; p.massVehicle_kg+p.massCargo_kg];
[aEmpty,gEmpty] = he_so_dong_co(p,massByPhase(1)/p.massReference_kg);
[aLoaded,gLoaded] = he_so_dong_co(p,massByPhase(2)/p.massReference_kg);
aByMass = [aEmpty; aLoaded];
gByMass = [gEmpty; gLoaded];

for k = 1:n
    forward = [cos(theta(k)), sin(theta(k))];
    left = [-forward(2), forward(1)];
    C(k, :) = M(k, :) + p.d*forward;
    [s(k), e2(k), linePoint(k, :)] = doc_line(track, C(k, :), forward, left, sPrev);
    sPrev = s(k);
    wheels = rpm(k, :)*rpmToMS;
    v(k) = mean(wheels);
    omega(k) = (wheels(2) - wheels(1))/p.b;

    % Cam bien ao tra ve giao diem voi tam line trong tam do cua day mat.
    % Mau kien hang duoc gan cho moi lan chay. Khong gia lap gia tri ADC.
    target = track.sEnd;
    if state <= 2, target = track.sLoad; end
    remaining = target - s(k);
    stopped = max(abs(wheels)) <= p.stopSpeed;
    inLoadMarker = abs(C(k, 1)-track.loadPoint(1)) <= p.lineWidth/2 && ...
        abs(C(k, 2)-track.loadPoint(2)) <= 0.050/2;

    if state == 1 && abs(remaining) <= p.stopGate && stopped && inLoadMarker
        state = 2;
        stateStart = t(k);
        loadStop = k;
    elseif state == 2 && t(k)-stateStart >= p.waitLoad
        state = 3;
        stateStart = t(k);
        release = k;
        remaining = track.sEnd - s(k);
    elseif state == 3 && abs(remaining) <= p.stopGate && stopped
        state = 4;
        stateStart = t(k);
        endStop = k;
    end
    phase(k) = state;
    massIndex = 1 + (state >= 3);
    mass_kg(k) = massByPhase(massIndex);

    if abs(e2(k)) > p.sensorSpan/2 || ~isfinite(e2(k))
        lostLine = true;
        break;
    end
    if k == n || (state == 4 && t(k)-stateStart >= p.stopWait)
        break;
    end

    if state == 1 || state == 3
        vRef(k) = min(p.vCruise, p.stopGain*max(remaining, 0));
        cruise(k) = vRef(k) >= p.vCruise && t(k)-stateStart >= 1;
        de = 0;
        if isfinite(prevError), de = (e2(k)-prevError)/p.Ts; end
        prevError = e2(k);

        % e2 duong khi line nam ben trai xe. PD cho omega duong de re trai.
        if dungPD
            omegaRef(k) = p.kpPD*e2(k) + p.kdPD*de;
        end
        % Giu hai banh quay tien. Gioi han toc do quay tai doan giam toc.
        omegaMax = 2*vRef(k)/p.b;
        omegaRef(k) = min(max(omegaRef(k), -omegaMax), omegaMax);
        wheelRef = vRef(k) + [-1, 1]*(p.b/2)*omegaRef(k);
        rpmRef(k, :) = wheelRef/rpmToMS;
        [pwm(k,:), integralPWM] = pi_banh(rpmRef(k,:),rpm(k,:),integralPWM,p);
    else
        % Lenh PWM=0. Van toc tiep tuc giam theo mo hinh, khong gan RPM=0.
        integralPWM(:) = 0;
        prevError = NaN;
    end

    rpm(k+1, :) = aByMass(massIndex,:).*rpm(k,:) + gByMass(massIndex,:).*pwm(k,:);
    stepWheels = (rpm(k+1, :)+rpm(k, :))*(rpmToMS/2);
    stepHeading = (stepWheels(2)-stepWheels(1))*p.Ts/p.b;
    midpoint = theta(k) + stepHeading/2;
    M(k+1, :) = M(k, :) + mean(stepWheels)*p.Ts*[cos(midpoint), sin(midpoint)];
    theta(k+1) = theta(k) + stepHeading;
end

% Ở mẫu chấm dứt khi đang chạy chưa có lệnh cho khoảng kế tiếp.
if state == 1 || state == 3
    vRef(k) = NaN; omegaRef(k) = NaN; rpmRef(k,:) = NaN; pwm(k,:) = NaN;
end
ix = 1:k;
q = struct('mau', track.mau, 't', t(ix), 'M', M(ix, :), 'C', C(ix, :), ...
    'theta', theta(ix), 'linePoint', linePoint(ix, :), 'e2', e2(ix), ...
    's', s(ix), 'v', v(ix), 'vRef', vRef(ix), 'omega', omega(ix), ...
    'omegaRef', omegaRef(ix), 'RPM', rpm(ix, :), 'RPMref', rpmRef(ix, :), ...
    'PWM', pwm(ix, :), 'mass_kg', mass_kg(ix), 'phase', phase(ix), 'loadStop', loadStop, ...
    'release', release, 'endStop', endStop, 'lostLine', lostLine, ...
    'completed', phase(k) == 4 && ~lostLine && t(k)-stateStart >= p.stopWait);
q.dungPD = dungPD;
q.b = p.b;
q.maxError_mm = 1000*max(abs(q.e2),[],'omitnan');
q.maxCurveError_mm = NaN;
q.endError_mm = NaN;
q.loadError_mm = NaN;
q.minCruise_mps = NaN;
turns = q.s >= track.cuts(2) & q.s <= track.cuts(7);
if any(turns)
    q.maxCurveError_mm = 1000*max(abs(q.e2(turns)),[],'omitnan');
end
if q.completed
    q.endError_mm = 1000*norm(q.C(end, :)-track.finish);
end
if isfinite(release)
    q.loadError_mm = 1000*norm(q.C(release, :)-track.loadPoint);
end
if any(cruise(ix))
    q.minCruise_mps = min(q.v(cruise(ix)));
end
end

function [sHit, e2, R] = doc_line(track, C, forward, left, sPrev)
% Giao day cam bien (truc ngang xe) voi doan line gan vi tri truoc do.
% Chi xet nhanh duoc chon theo mau, mo phong lua nhanh ly tuong.
lo = min(numel(track.s)-1, max(1, floor((sPrev-0.12)/track.ds)+1));
hi = max(lo+1, min(numel(track.s), ceil((sPrev+0.12)/track.ds)+1));
xy = track.xy(lo:hi, :);
delta = xy-C;
xLocal = delta*forward.';
crossings = find(xLocal(1:end-1) <= 0 & xLocal(2:end) >= 0 & diff(xLocal) > 0);
if isempty(crossings)
    % Gan dau/cuoi line, dung diem dau mut va chieu tiep tuyen de tinh quang duong.
    [~, j] = min(sum(delta.^2, 2));
    idx = lo+j-1;
    if idx ~= 1 && idx ~= numel(track.s)
        sHit = sPrev; e2 = NaN; R = [NaN NaN]; return;
    end
    R = track.xy(idx, :);
    tangent = [cos(track.theta(idx)), sin(track.theta(idx))];
    sHit = track.s(idx) + dot(C-R, tangent);
else
    j = crossings(1);
    fraction = -xLocal(j)/(xLocal(j+1)-xLocal(j));
    R = xy(j, :) + fraction*(xy(j+1, :)-xy(j, :));
    idx = lo+j-1;
    sHit = track.s(idx) + fraction*(track.s(idx+1)-track.s(idx));
end
e2 = dot(R-C, left);
end

function [u,integralPWM] = pi_banh(ref,rpm,integralPWM,p)
    speedError = ref - rpm;
    nextI = integralPWM + p.kiPI.*speedError*p.Ts;
    cmd = p.kpPI.*speedError + nextI;
    winding = (cmd > p.pwmMax & speedError > 0) | (cmd < 0 & speedError < 0);
    nextI(winding) = integralPWM(winding);
    integralPWM = nextI;
    u = min(max(p.kpPI.*speedError + integralPWM, 0), p.pwmMax);
end

function [a,g] = he_so_dong_co(p, massRatio)
% Xấp xỉ quán tính tăng theo tổng khối lượng: tau = tau_V1 * massRatio.
% Giữ hệ số khuếch đại xác lập của động cơ theo mô hình V1.
a = exp(-p.motorPole*p.Ts/massRatio);
g = (p.motorNum./p.motorPole).*(1-a);
end

function z = thu_buoc(p)
% Phép thử bước hai vòng PI từ 0 lên tốc độ hành trình sau 0.2 s.
z.t = (0:p.Ts:1.6)';
z.ref = p.vCruise*(z.t >= 0.2)*60/(2*pi*p.rWheel);
n = numel(z.t);
z.RPM = zeros(n,2); z.PWM = zeros(n,2);
I = [0 0];
% Phép thử động cơ riêng dùng mô hình nhận dạng ở tải quy chiếu.
[a,g] = he_so_dong_co(p,1);
for k = 1:n
    [z.PWM(k,:),I] = pi_banh(z.ref(k),z.RPM(k,:),I,p);
    if k < n, z.RPM(k+1,:) = a.*z.RPM(k,:) + g.*z.PWM(k,:); end
end
z.v = z.RPM*(2*pi*p.rWheel/60);
end

function s = trang_thai(q)
if q.lostLine, s = 'Mất line';
elseif q.completed, s = 'Đã dừng tại đích';
else, s = 'Hết thời gian mô phỏng'; end
end

function ve_bao_cao(bat,p,thuMuc)
% Các hình báo cáo dùng dữ liệu theo thời gian của mỗi nhánh.
nhanh = [' — Nhánh ',bat.mau];
mmPerRpm = 1000*(2*pi*p.rWheel/60);

[fig,ax] = tao_hinh(['Sai số bám line',nhanh]);
plot(ax,bat.t,1000*bat.e2,'Color',[0.72 0.19 0.15],'LineWidth',1.3);
yline(ax,p.e2Band_mm,'k--',sprintf('+%g mm',p.e2Band_mm));
yline(ax,-p.e2Band_mm,'k--',sprintf('−%g mm',p.e2Band_mm));
xlabel(ax,'Thời gian (s)'); ylabel(ax,'e_2 (mm)');
moc_nhan_hang(ax,bat);
exportgraphics(fig,fullfile(thuMuc,'01_Sai_so_bam_line.png'),'Resolution',220);

[fig,ax] = tao_hinh(['Vận tốc hai bánh',nhanh]);
cap_banh(ax,bat.t,bat.RPM*mmPerRpm,'Vận tốc bánh (mm/s)');
xlabel(ax,'Thời gian (s)');
moc_nhan_hang(ax,bat);
exportgraphics(fig,fullfile(thuMuc,'02_Van_toc_hai_banh.png'),'Resolution',220);
end

function [fig,ax] = tao_hinh(ten)
fig = figure('Tag','MO_PHONG_V4','Color','w','Name',ten,'NumberTitle','off', ...
    'Position',[90 80 1020 660]);
if nargout > 1
    ax = axes('Parent',fig);
    hold(ax,'on');
    title(ax,ten);
    grid(ax,'on'); box(ax,'on');
end
end

function moc_nhan_hang(ax,q)
if isfinite(q.release) && q.mass_kg(q.release) > q.mass_kg(1)
    xline(ax,q.t(q.release),':',sprintf('Nhận hàng | %g kg',q.mass_kg(q.release)), ...
        'Color',[0.35 0.35 0.35],'HandleVisibility','off');
end
end

function cap_banh(ax,t,y,nhan)
plot(ax,t,y(:,1),'-','Color',[0.02 0.38 0.66],'LineWidth',1.35,'DisplayName','Trái');
hold(ax,'on');
plot(ax,t,y(:,2),'--','Color',[0.72 0.19 0.15],'LineWidth',1.35,'DisplayName','Phải');
grid(ax,'on'); ylabel(ax,nhan);
legend(ax,'Location','best');
end

function [trail,body] = ve_ban_do(ax,tracks,q,k)
hold(ax,'on');
for j = 1:2
    ref = tracks(j).xy*1000;
    plot(ax,ref(:,1),ref(:,2),'-','Color',[.72 .72 .72],'LineWidth',3, ...
        'HandleVisibility','off');
end
rectangle(ax,'Position',[-2013 -25 26 50],'FaceColor',[.25 .25 .25],'EdgeColor','none');
text(ax,-2000,-130,'Vạch tải','HorizontalAlignment','center');
text(ax,0,-105,'Bắt đầu','HorizontalAlignment','right');
text(ax,0,1550,'Đỏ','HorizontalAlignment','right');
text(ax,0,555,'Xanh','HorizontalAlignment','right');
trail = plot(ax,q.C(1:k,1)*1000,q.C(1:k,2)*1000,'b-','LineWidth',1.5);
body = plot(ax,NaN,NaN,'o-','Color',[.78 .15 .12],'LineWidth',2,'MarkerSize',4);
ve_truc(body,q,k);
axis(ax,'equal'); xlim(ax,[-3270 240]); ylim(ax,[-240 1720]); grid(ax,'on');
xlabel(ax,'x (mm)'); ylabel(ax,'y (mm)');
title(ax,['Nhánh ',q.mau,' — ',trang_thai(q)]);
legend(ax,[trail body],{'Tâm dãy cảm biến','Trục bánh và đầu xe'},'Location','southoutside');
end

function ve_truc(h,q,k)
f = [cos(q.theta(k)),sin(q.theta(k))];
n = [-f(2),f(1)];
xy = [q.M(k,:)+q.b*n/2; q.M(k,:)-q.b*n/2; q.C(k,:); q.M(k,:)+q.b*n/2];
set(h,'XData',1000*xy(:,1),'YData',1000*xy(:,2));
end

function hoat_hinh(tracks,q,p)
fig = figure('Tag','MO_PHONG_V4','Color','w','Name',['Xe giao hàng — Nhánh ',q.mau], ...
    'NumberTitle','off','Position',[70 90 1150 650]);
ax = axes('Parent',fig);
[trail,marker] = ve_ban_do(ax,tracks,q,1);
legend(ax,'off');
delete(marker);
xe = hgtransform('Parent',ax);
% Hình minh họa theo XE_THEO_MAU, tọa độ cục bộ tính bằng mm.
% Gốc đặt tại tâm trục bánh, trục x hướng về đầu xe.
patch('Parent',xe,'XData',[-200 80 80 -200],'YData',[-90 -90 90 90], ...
    'FaceColor',[.67 .78 .94],'EdgeColor',[.12 .23 .38]);
for ben = [-1 1]
    y = ben*1000*p.b/2;
    line('Parent',xe,'XData',[-1 1]*1000*p.rWheel,'YData',[y y], ...
        'Color','k','LineWidth',6);
end
line('Parent',xe,'XData',-145,'YData',0,'Marker','o','MarkerFaceColor','k','Color','k');
line('Parent',xe,'XData',[1 1]*1000*p.d,'YData',[-1 1]*500*p.sensorSpan, ...
    'Color',[0 .45 .57],'LineWidth',3);
mauHang = [.85 .12 .14];
if strcmp(q.mau,'xanh'), mauHang = [.10 .40 .90]; end
bx = [-40 40 40 -40]; by = [-32 -32 32 32];
hang = patch(ax,bx-2000,by-185,mauHang,'EdgeColor','k');
if p.massCargo_kg == 0
    set(hang,'Visible','off');
end
daNhan = false;
names = {'Đến trạm tải','Chờ nhận hàng','Giao hàng','Dừng ở đích'};
stride = max(1,round(.05/p.Ts));
for k = unique([1:stride:numel(q.t),numel(q.t)])
    if ~isgraphics(fig), return; end
    x = 1000*q.M(k,1); y = 1000*q.M(k,2);
    xe.Matrix = makehgtform('translate',[x y 0],'zrotate',q.theta(k));
    if q.phase(k) >= 3 && ~daNhan
        set(hang,'Parent',xe,'XData',bx-60,'YData',by,'ZData',ones(size(bx)));
        daNhan = true;
    end
    set(trail,'XData',1000*q.C(1:k,1),'YData',1000*q.C(1:k,2));
    title(ax,sprintf('Nhánh %s | %.2f s | %s | %.2f kg', ...
        q.mau,q.t(k),names{q.phase(k)},q.mass_kg(k)));
    drawnow;
    pause(stride*p.Ts/2);
end
end
