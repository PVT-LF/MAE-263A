function xyz = paperToWorld(u,v,lift,distance,centerZ,wallNormal,paperRight)
xyz = (distance-lift)*wallNormal + u*paperRight + (centerZ+v)*[0 0 1];
end
