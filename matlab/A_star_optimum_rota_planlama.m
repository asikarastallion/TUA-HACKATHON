clc; clear; close all;

% ==========================================================
% 1. GRID + HARİTA (NASA DARK MODE UI)
% ==========================================================
gridSize = 100;
mapMatrix = zeros(gridSize);
clearance = 4;
craters = [30, 30, 12; 
           70, 40, 15; 
           40, 75, 10; 
           80, 80, 8; 
           15, 60, 9];

figure('Color', [0.05 0.08 0.12], 'Name', 'GCS: Otonom Rota Planlama', 'NumberTitle', 'off', 'Position', [100, 100, 800, 800]);
set(gca, 'Color', [0.02 0.04 0.06], 'XColor', [0.2 0.8 0.8], 'YColor', [0.2 0.8 0.8]);
axis([0 gridSize 0 gridSize]);
grid on; hold on;
title('YER KONTROL: Gerçek Yumuşatmalı A* Navigasyonu (Yavaş Çekim)', 'Color', 'w', 'FontSize', 14);
xlabel('Kinhom Koordinatı (X)', 'Color', 'c'); ylabel('Kinhom Koordinatı (Y)', 'Color', 'c');

[X, Y] = meshgrid(1:gridSize, 1:gridSize);
visited = zeros(gridSize);
hVis = imagesc(visited);
colormap(hot);
set(gca,'YDir','normal');
alpha(0.15);
theta = linspace(0,2*pi,60);

for i = 1:size(craters,1)
    cx = craters(i,1); cy = craters(i,2); r = craters(i,3);
    fill(cx + (r+clearance)*cos(theta), cy + (r+clearance)*sin(theta), ...
         [1 0 0], 'EdgeColor', 'r', 'LineStyle', '--', 'FaceAlpha', 0.1);
    fill(cx + r*cos(theta), cy + r*sin(theta), ...
        [0.2 0.2 0.2], 'EdgeColor', [0.5 0.5 0.5], 'LineWidth', 1.5);
    mask = (X-cx).^2 + (Y-cy).^2 <= (r+clearance)^2;
    mapMatrix(mask) = 1;
end

startLoc = [5,5]; endLoc = [95,95];
plot(startLoc(1),startLoc(2),'s','MarkerFaceColor','g', 'MarkerEdgeColor', 'w', 'MarkerSize', 10);
plot(endLoc(1),endLoc(2),'p','MarkerFaceColor','y', 'MarkerEdgeColor', 'w', 'MarkerSize', 14);

hudBox = annotation('textbox', [0.15 0.75 0.3 0.15], 'String', 'SİSTEM BAŞLATILIYOR...', ...
    'Color', 'g', 'BackgroundColor', [0 0 0], 'FaceAlpha', 0.7, 'EdgeColor', 'g', ...
    'FontName', 'Courier', 'FontSize', 10, 'FitBoxToText', 'on');
pause(1.5); % Sistem başlatma beklemesi

% ==========================================================
% 2. A* EXPLORATION (YAVAŞLATILMIŞ TARAMA)
% ==========================================================
set(hudBox, 'String', sprintf('STATUS: YÖRÜNGE HESAPLANIYOR...\nALGORİTMA: A-STAR\n---------------------\nHEDEF: [%d, %d]', endLoc(1), endLoc(2)));
dx = [1 -1 0 0 1 1 -1 -1];
dy = [0 0 1 -1 1 -1 1 -1];
cost = [1 1 1 1 1.4 1.4 1.4 1.4];
gScore = inf(gridSize);
gScore(startLoc(2),startLoc(1)) = 0;
parentX = zeros(gridSize); parentY = zeros(gridSize);
openList = [startLoc(1), startLoc(2), 0, 0];
closed = false(gridSize);

disp('>> A* exploration başladı...');
iterCount = 0;

while ~isempty(openList)
    [~, idx] = min(openList(:,3));
    node = openList(idx,:);
    openList(idx,:) = [];
    cx = node(1); cy = node(2);
    
    if closed(cy,cx); continue; end
    
    closed(cy,cx) = true;
    visited(cy,cx) = 1;
    
    iterCount = iterCount + 1;
    % DİKKAT: Ekran güncelleme sıklığını artırdık ve pause ekledik
    if mod(iterCount, 2) == 0 
        set(hVis,'CData',visited);
        drawnow; 
        pause(0.005); % Harita tarama animasyonunu izlenebilir kılan gecikme
    end
    
    if cx == endLoc(1) && cy == endLoc(2)
        break;
    end
    
    for i=1:8
        nx = cx + dx(i); ny = cy + dy(i);
        if nx<1 || ny<1 || nx>gridSize || ny>gridSize; continue; end
        if mapMatrix(ny,nx)==1; continue; end
        
        newCost = gScore(cy,cx) + cost(i);
        if newCost < gScore(ny,nx)
            gScore(ny,nx) = newCost;
            parentX(ny,nx) = cx; parentY(ny,nx) = cy;
            h = norm([nx ny]-endLoc);
            f = newCost + h;
            openList = [openList; nx ny f newCost];
        end
    end
end
set(hVis,'CData',visited); drawnow;

% ==========================================================
% 3. KESİKLİ A* PATH
% ==========================================================
path = [];
cx = endLoc(1); cy = endLoc(2);
while ~(cx==startLoc(1) && cy==startLoc(2))
    path = [[cx cy]; path];
    tx = parentX(cy,cx); ty = parentY(cy,cx);
    cx = tx; cy = ty;
end
path = [startLoc; path];
plot(path(:,1),path(:,2), '--', 'Color', [0.4 0.4 0.4], 'LineWidth', 1.5);
disp('>> Kesikli A* yol bulundu.');

set(hudBox, 'String', sprintf('STATUS: HAM ROTA BULUNDU\n---------------------\nYUMUŞATMA (SPLINE)\nBEKLENİYOR...'));
pause(1.5); % Rota bulunduktan sonraki izleme payı

% ==========================================================
% 4. MATEMATİKSEL ROTA YUMUŞATMA (GERÇEK SPLINE)
% ==========================================================
set(hudBox, 'String', sprintf('STATUS: ROTAYA SPLINE İNTERPOLASYONU\nUYGULANIYOR...\n---------------------'));
disp('>> Spline yumuşatma başlıyor...');

% 1. Adım: Noktaları seyrelt (Köşeleri kırmak için)
skip = 3;
idx = unique([1:skip:size(path,1), size(path,1)]); 
coarsePath = path(idx, :);

% 2. Adım: Kümülatif mesafe parametresi (t) hesapla
t = zeros(size(coarsePath, 1), 1);
for i = 2:length(t)
    t(i) = t(i-1) + norm(coarsePath(i,:) - coarsePath(i-1,:));
end

% 3. Adım: Sık ve pürüzsüz noktalar oluştur
t_fine = linspace(0, t(end), 300);
sx = interp1(t, coarsePath(:,1), t_fine, 'spline');
sy = interp1(t, coarsePath(:,2), t_fine, 'spline');

% Lazer Animasyonu (Yavaşlatıldı)
hSmooth = plot(sx(1),sy(1), '-', 'Color', [0 1 1], 'LineWidth', 2.5);

for i=1:length(t_fine)
    set(hSmooth,'XData',sx(1:i),'YData',sy(1:i));
    drawnow;
    pause(0.01); % Lazerin çizilişini yavaşlattık
end
disp('>> Yumuşatılmış rota tamamlandı.');
pause(1); % Araç kalkış yapmadan önce 1 saniye bekle

% ==========================================================
% 5. AGENT FOLLOW (YAVAŞLATILMIŞ AERODİNAMİK UZAY ARACI)
% ==========================================================
disp('>> Araç göreve başlıyor...');

roverBaseX = [-2, 2, -2]; 
roverBaseY = [1.5, 0, -1.5];
hAgent = patch(roverBaseX + sx(1), roverBaseY + sy(1), 'c', 'EdgeColor', 'w', 'LineWidth', 1.5);

for i=1:(length(t_fine)-1)
    % Aracın Yönelimi (Heading / Yaw)
    yaw = atan2(sy(i+1) - sy(i), sx(i+1) - sx(i));
    R = [cos(yaw) -sin(yaw); sin(yaw) cos(yaw)];
    
    rotatedCoords = R * [roverBaseX; roverBaseY];
    newX = rotatedCoords(1,:) + sx(i);
    newY = rotatedCoords(2,:) + sy(i);
    
    set(hAgent, 'XData', newX, 'YData', newY);
    set(hudBox, 'String', sprintf('STATUS: SEYİR HALİNDE\n---------------------\nX: %.2f\nY: %.2f\nYAW: %.1f Drc', sx(i), sy(i), rad2deg(yaw)));
    
    drawnow;
    pause(0.05); % ARACIN İLERLEME HIZI: Süzülerek gidiş için 0.05 yapıldı
end

set(hudBox, 'String', sprintf('STATUS: GÖREV BAŞARILI!\n---------------------\nARAÇ HEDEFE ULAŞTI.'));
set(hudBox, 'Color', 'y', 'EdgeColor', 'y');
disp('>> Görev başarıyla tamamlandı.');