function fig = plotTachikomaTerrainProducts(heightMap, features, options)
%PLOTTACHIKOMATERRAINPRODUCTS Visualize height, uncertainty, and preprocess layers.

arguments
    heightMap struct
    features struct
    options.visible (1, 1) logical = true
end

visibility = 'off';
if options.visible
    visibility = 'on';
end
fig = figure('Visible', visibility, 'Name', 'Tachikoma terrain preprocessing');
tl = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact');
ax1 = nexttile(tl);
imagesc(ax1, heightMap.xVector, heightMap.yVector, heightMap.height);
axis(ax1, 'xy', 'equal', 'tight');
title(ax1, 'measured height');
colorbar(ax1);
ax2 = nexttile(tl);
imagesc(ax2, heightMap.xVector, heightMap.yVector, heightMap.sigma);
axis(ax2, 'xy', 'equal', 'tight');
title(ax2, 'height sigma');
colorbar(ax2);
ax3 = nexttile(tl);
imagesc(ax3, features.xVector, features.yVector, features.slopeDeg);
axis(ax3, 'xy', 'equal', 'tight');
title(ax3, 'local slope [deg]');
colorbar(ax3);
ax4 = nexttile(tl);
imagesc(ax4, features.xVector, features.yVector, features.roughness);
axis(ax4, 'xy', 'equal', 'tight');
title(ax4, 'roughness');
colorbar(ax4);
ax5 = nexttile(tl);
imagesc(ax5, features.xVector, features.yVector, features.footability);
axis(ax5, 'xy', 'equal', 'tight');
title(ax5, 'footability');
clim(ax5, [0, 1]);
colorbar(ax5);
ax6 = nexttile(tl);
imagesc(ax6, features.xVector, features.yVector, features.traversability);
axis(ax6, 'xy', 'equal', 'tight');
title(ax6, 'traversability');
clim(ax6, [0, 1]);
colorbar(ax6);
xlabel(tl, 'robot-centric x [m]');
ylabel(tl, 'robot-centric y [m]');
end
