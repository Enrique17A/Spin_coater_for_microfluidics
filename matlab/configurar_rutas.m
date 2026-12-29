%% configurar_rutas.m — ejecutar una vez por sesión de MATLAB, desde cualquier carpeta.
% Agrega matlab/ y las carpetas de datos a la ruta, porque los scripts abren los CSV por su nombre.
raiz = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(raiz, 'matlab'));
addpath(fullfile(raiz, 'data', 'identificacion'));
addpath(fullfile(raiz, 'data', 'control'));
addpath(fullfile(raiz, 'data', 'corridas'));
fprintf('Rutas agregadas desde %s\n', raiz);
