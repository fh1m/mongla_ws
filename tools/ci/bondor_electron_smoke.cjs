// Instrument the actual compiled Electron application. No renderer, preload,
// connection status or MAVLink implementation is substituted. This wrapper only
// observes native lifecycle/IPC, forbids transport/command invocations and clicks
// three explicitly safe navigation entries in a fresh disconnected profile.
'use strict'

const assert = require('node:assert/strict')
const fs = require('node:fs')
const path = require('node:path')
const { pathToFileURL } = require('node:url')
const { app, ipcMain } = require('electron')

function required(name) {
  assert.ok(process.env[name], `${name} is required`)
  return path.resolve(process.env[name])
}
const appDir = required('BONDOR_SMOKE_APP')
const evidence = required('BONDOR_SMOKE_EVIDENCE')
const profile = required('BONDOR_SMOKE_PROFILE')
const mainEntry = path.join(appDir, 'out/main/index.js')
const expectedURL = pathToFileURL(path.join(appDir, 'out/renderer/index.html')).href
fs.mkdirSync(evidence, { recursive: true })
fs.mkdirSync(profile, { recursive: true })
app.setPath('userData', profile)
app.setPath('sessionData', profile)
delete process.env.ELECTRON_RENDERER_URL

const report = {
  status: 'running', started_utc: new Date().toISOString(), versions: process.versions,
  app_entry: mainEntry, expected_renderer_url: expectedURL,
  scope: 'Actual built main/preload/renderer with read-only native IPC; no vehicle connection',
  browser_flags: ['--no-sandbox', '--disable-gpu'],
  ipc_calls: {}, console: [], observations: [], screenshots: [], errors: [],
  hardware_qualified: false,
}
let window = null
let finishing = false
const save = () => fs.writeFileSync(path.join(evidence, 'electron-smoke.json'), JSON.stringify(report, null, 2) + '\n')
const deadline = setTimeout(() => void fail(new Error('Desktop smoke exceeded 60 seconds')), 60000)
save()

async function screenshot(win, name) {
  const capture = await win.webContents.capturePage()
  assert.equal(capture.isEmpty(), false, 'native page capture is empty')
  const size = capture.getSize()
  assert.ok(size.width >= 900 && size.height >= 550, 'captured window is unexpectedly small')
  // A uniform blank framebuffer is not successful rendering, even with a live DOM.
  const bitmap = capture.toBitmap()
  const stride = Math.max(4, Math.floor(bitmap.length / (4 * 65536)) * 4)
  const colors = new Set()
  for (let i = 0; i + 3 < bitmap.length && colors.size < 32; i += stride) {
    colors.add(bitmap.readUInt32LE(i))
  }
  assert.ok(colors.size >= 8, 'native capture appears blank or unpainted')
  const file = `${name}.png`
  fs.writeFileSync(path.join(evidence, file), capture.toPNG())
  report.screenshots.push({ file, ...size, sampled_colors: colors.size })
  save()
}

async function fail(error) {
  if (finishing) return
  finishing = true
  clearTimeout(deadline)
  report.status = 'failed'
  report.errors.push(error?.stack || String(error))
  report.finished_utc = new Date().toISOString()
  save()
  // A failed renderer may still provide a useful native screenshot. A crash or
  // hung capture never turns into a pass and cannot hold the job indefinitely.
  if (window && !window.isDestroyed() && !window.webContents.isDestroyed()) {
    try {
      await Promise.race([
        screenshot(window, 'failure'),
        new Promise((_, reject) => setTimeout(() => reject(new Error('failure capture timeout')), 1000)),
      ])
    } catch (captureError) {
      report.errors.push(`failure capture: ${captureError.message}`)
    }
  }
  save()
  console.error(report.errors.join('\n'))
  app.exit(1)
}

process.on('uncaughtException', error => void fail(error))
process.on('unhandledRejection', error => void fail(error))
app.on('before-quit', event => {
  if (!finishing) {
    event.preventDefault()
    void fail(new Error('Application quit before the desktop checks completed'))
  }
})

// The real handlers still supply their real results. An unexpected auto-connect
// or command is rejected before its handler can open a transport or send data.
// Merely registering the application's normal handlers is allowed.
const readOnly = new Set(['bondor:getStatus', 'bondor:getSettings', 'bondor:listSerialPorts'])
const register = ipcMain.handle.bind(ipcMain)
ipcMain.handle = (channel, handler) => register(channel, (event, ...args) => {
  report.ipc_calls[channel] = (report.ipc_calls[channel] || 0) + 1
  if (!readOnly.has(channel)) {
    const error = new Error(`Desktop smoke attempted forbidden IPC: ${channel}`)
    void fail(error)
    throw error
  }
  return handler(event, ...args)
})

const snapshotScript = `
(async () => {
  const root = document.getElementById('root');
  const apiReady = !!window.bondor && typeof window.bondor.getStatus === 'function';
  const buttons = [...document.querySelectorAll('button')].map(b => ({
    text: b.innerText.trim(), disabled: b.disabled
  }));
  return {
    title: document.title, ready_state: document.readyState,
    root_children: root ? root.childElementCount : 0,
    text: root ? root.innerText.slice(0, 5000) : '',
    page: document.querySelector('header h6')?.textContent?.trim() || '',
    api_ready: apiReady, status: apiReady ? await window.bondor.getStatus() : null,
    buttons
  };
})()
`

async function loadedPage(win, label) {
  const until = Date.now() + 10000
  let state
  do {
    if (finishing) throw new Error('Desktop smoke already stopped')
    state = await win.webContents.executeJavaScript(snapshotScript)
    if (state.root_children && state.api_ready && state.page === label && win.isVisible()) break
    await new Promise(resolve => setTimeout(resolve, 50))
  } while (Date.now() < until)
  assert.equal(win.webContents.getURL(), expectedURL, 'application did not load the production renderer')
  assert.equal(win.isVisible(), true, 'application never showed its desktop window')
  assert.equal(state.page, label, `did not render ${label}`)
  assert.ok(state.root_children && state.api_ready, 'React root or native preload API is missing')
  assert.equal(state.status?.connected, false, 'smoke must remain disconnected')
  assert.match(state.text, /\bBondor\b/)
  assert.match(state.text, /\bOffline\b/)
  assert.ok(state.buttons.some(b => b.text === 'Connect' && !b.disabled), 'offline connection control is missing')
  if (label === 'Dive') {
    assert.ok(state.buttons.some(b => b.text === 'Arm' && b.disabled), 'arming must be disabled offline')
  }
  if (label === 'Inspector') assert.match(state.text, /No messages yet\./)
  report.observations.push(state)
  save()
  // Let React/Chromium complete a paint before capturing the native framebuffer.
  await win.webContents.executeJavaScript('new Promise(r => requestAnimationFrame(() => requestAnimationFrame(r)))')
}

async function navigate(win, label) {
  assert.ok(['Dive', 'Parameters', 'Inspector'].includes(label))
  await win.webContents.executeJavaScript(`(() => {
    const wanted = ${JSON.stringify(label)};
    const entries = [...document.querySelectorAll('[role="button"]')];
    const entry = entries.find(e => e.innerText.trim() === wanted);
    if (!entry) throw new Error('Missing safe navigation entry: ' + wanted);
    entry.click();
  })()`)
  await loadedPage(win, label)
}

async function scenario(win) {
  await loadedPage(win, 'Dive')
  await screenshot(win, '01-dive-offline')
  await navigate(win, 'Parameters')
  await screenshot(win, '02-parameters-offline')
  await navigate(win, 'Inspector')
  await screenshot(win, '03-inspector-offline')
  await navigate(win, 'Dive')
  assert.ok(report.ipc_calls['bondor:getStatus'] > 0, 'no native status IPC was exercised')
  assert.equal(report.errors.length, 0)
  if (finishing) return
  finishing = true
  clearTimeout(deadline)
  report.status = 'passed'
  report.finished_utc = new Date().toISOString()
  save()
  console.log(JSON.stringify({ status: report.status, screenshots: report.screenshots, ipc_calls: report.ipc_calls }))
  app.exit(0)
}

app.on('browser-window-created', (_event, win) => {
  if (window) return void fail(new Error('Unexpected additional application window'))
  window = win
  win.on('unresponsive', () => void fail(new Error('Application window became unresponsive')))
  const web = win.webContents
  web.on('preload-error', (_event, file, error) => void fail(new Error(`Preload failed (${file}): ${error.stack || error}`)))
  web.on('render-process-gone', (_event, details) => void fail(new Error(`Renderer exited: ${JSON.stringify(details)}`)))
  web.on('did-fail-load', (_event, code, description, url, mainFrame) => {
    if (mainFrame) void fail(new Error(`Renderer load failed ${code}: ${description}; ${url}`))
  })
  web.on('console-message', (_event, level, message, line, source) => {
    report.console.push({ level, message, line, source })
    if (level === 3) void fail(new Error(`Renderer console error: ${message}`))
  })
  web.once('did-finish-load', () => void scenario(win).catch(fail))
})

assert.ok(fs.statSync(mainEntry).isFile(), 'production main bundle is absent')
require(mainEntry)
