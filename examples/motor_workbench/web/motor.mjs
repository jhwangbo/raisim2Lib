import {fetchOk, writeModuleFile} from './viewer-examples.mjs';

function download(name, blob) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}

async function droppedFiles(directory) {
  const files = [];
  async function read(dir, depth, path) {
    const reader = dir.createReader();
    for (;;) {
      const entries = await new Promise((resolve, reject) => reader.readEntries(resolve, reject));
      if (!entries.length) break;
      for (const entry of entries) {
        if (entry.name.startsWith('.')) continue;
        if (entry.isDirectory && depth < 3) await read(entry, depth + 1, path + '/' + entry.name);
        if (entry.isFile) {
          const file = await new Promise((resolve, reject) => entry.file(resolve, reject));
          files.push({file, path});
          if (files.length > 10000) throw Error('Select a smaller folder containing one motor drawing.');
        }
      }
    }
  }
  await read(directory, 0, directory.name);
  return files;
}

function selectFiles(list, directory) {
  if (list.length > 10000) throw Error('Select a smaller folder containing one motor drawing.');
  const roles = [/(statorlamination|statorcore|statoriron)$/, /(rotorlamination|rotorcore|rotoriron)$/,
                 /(slotareas?|windingarea|statorslotwinding)$/, /rotormagnets?$/];
  const groups = new Map(), files = [];
  let folder;
  for (const item of list) {
    const file = item.file || item;
    const path = item.path ?? (file.webkitRelativePath || '').split('/').slice(0, -1).join('/');
    if (path.split('/').some(part => part.startsWith('.')) || file.name.startsWith('.')) continue;
    if (/[/\\\x00]/.test(file.name)) throw Error('Invalid filename.');
    if (/\.(stp|step|igs|iges)$/i.test(file.name) || (!directory && /\.json$/i.test(file.name))) {
      files.push(file);
      continue;
    }
    if (!/\.stl$/i.test(file.name)) continue;
    const stem = file.name.slice(0, -4).toLowerCase().replace(/[^a-z]/g, '');
    const role = roles.findIndex(pattern => pattern.test(stem));
    if (role < 0) continue;
    if (folder !== undefined && path !== folder) throw Error('Choose a single STL drawing folder.');
    if (groups.has(role)) throw Error('Duplicate STL part group.');
    folder = path;
    groups.set(role, file);
  }
  if (groups.size) {
    if (groups.size !== roles.length) throw Error('Incomplete STL drawing folder.');
    if (!directory && files.length) throw Error('Select one motor drawing or one project.');
    return {drawing:true, files:Array.from(groups.values())};
  }
  if (files.length !== 1) throw Error('Choose one STEP or IGES assembly, four STL groups or a project JSON.');
  return {drawing:false, files};
}

export async function installMotorWorkbench(module, canvas) {
  document.body.classList.add('motor-workbench');
  for (const font of ['roboto/Roboto-Medium.ttf', 'uicons/uicons-regular-rounded-fem.ttf']) {
    const response = await fetchOk(new URL(font.split('/')[1], import.meta.url), 'the workbench font');
    writeModuleFile(module, module._rayrai_example_write_file, '/examples/rsc/fonts/' + font,
                    new Uint8Array(await response.arrayBuffer()));
  }

  let screenshot;
  function onGraphics(gpu) {
    const present = gpu.present.bind(gpu);
    gpu.present = (...args) => {
      const result = present(...args);
      if (screenshot) {
        const name = screenshot;
        screenshot = undefined;
        canvas.toBlob(blob => blob ? download(name, blob) : report(Error('Screenshot failed.')));
      }
      return result;
    };
  }

  const input = document.createElement('input');
  input.type = 'file';
  input.multiple = true;
  input.hidden = true;
  input.accept = '.json,.stp,.step,.igs,.iges,.stl';
  input.setAttribute('aria-label', 'Open motor project or CAD file');
  const folderInput = document.createElement('input');
  folderInput.type = 'file';
  folderInput.hidden = true;
  folderInput.webkitdirectory = true;
  folderInput.id = 'motor-folder';
  folderInput.setAttribute('aria-label', 'Open motor folder');
  document.body.append(input, folderInput);
  function choose(folder) {
    const picker = folder ? folderInput : input;
    picker.value = '';
    picker.click();
  }

  let state = {}, importing = false;
  const stored = [];
  function releaseFiles() {
    importing = false;
    for (const file of stored.splice(0)) module.FS_unlink(file);
  }
  async function surface(bytes, extension) {
    const worker = new Worker(new URL('./fem-cad-worker.js', import.meta.url));
    try {
      return await new Promise((resolve, reject) => {
        worker.onerror = e => reject(Error(e.message));
        worker.onmessage = ({data}) => data.error ? reject(Error(data.error)) : resolve(data.bytes);
        worker.postMessage({bytes, extension, elementSize: 0.001, surfaceTolerance: 0.00001,
                            surfaceOnly: true}, [bytes.buffer]);
      });
    } finally {
      worker.terminate();
    }
  }

  async function importFiles(list, directory = false) {
    if (importing || state.pending || state.preview) throw Error('Finish the current solve or import first.');
    const {drawing, files} = selectFiles(list, directory);
    if (files.reduce((sum, f) => sum + f.size, 0) > 128 * 1024 * 1024)
      throw Error('Select at most 128 MB of geometry.');
    importing = true;
    const root = '/examples/rsc/motor';
    let path = root;
    try {
      for (const file of files) {
        const ext = file.name.slice(file.name.lastIndexOf('.')).toLowerCase();
        let bytes = new Uint8Array(await file.arrayBuffer());
        if (!drawing) {
          path += ext === '.json' ? '/project.json' : '/assembly.rfs';
          if (ext !== '.json') bytes = await surface(bytes, ext);
        }
        if (state.pending || state.preview) throw Error('Finish the current solve or import first.');
        writeModuleFile(module, module._rayrai_example_write_file, drawing ? root + '/' + file.name : path, bytes);
        stored.push(drawing ? root + '/' + file.name : path);
      }
      writeModuleFile(module, module._rayrai_example_drop_file, path, new Uint8Array());
    } catch (error) {
      releaseFiles();
      throw error;
    }
  }
  const report = error => window.alert(error.message || String(error));
  input.onchange = () => importFiles(input.files).catch(report);
  folderInput.onchange = () => importFiles(folderInput.files, true).catch(report);
  canvas.addEventListener('dragover', event => event.preventDefault());
  canvas.addEventListener('drop', event => {
    event.preventDefault();
    const entries = Array.from(event.dataTransfer.items, item => item.webkitGetAsEntry?.()).filter(Boolean);
    if (entries.some(item => item.isDirectory)) {
      if (entries.length !== 1) return report(Error('Drop a single motor folder.'));
      droppedFiles(entries[0]).then(rows => importFiles(rows, true)).catch(report);
    } else importFiles(event.dataTransfer.files).catch(report);
  });
  globalThis.raisimMotor = {
    state: () => state, update: json => { state = JSON.parse(json); },
    open: choose, importFiles, releaseFiles, onGraphics, screenshot: name => { screenshot = name; },
    download: (name, bytes) => download(name, new Blob([bytes])),
  };
  const notices = document.createElement('a');
  notices.href = './motor-notices.txt';
  notices.textContent = 'Motor notices';
  const source = document.createElement('a');
  source.href = './motor-source.zip';
  source.download = 'motor-source.zip';
  source.textContent = 'Source code';
  document.querySelector('footer').append(notices, source);
}
