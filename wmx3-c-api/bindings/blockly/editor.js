import {examples, generate, install} from './blocks.js'
const B = window.Blockly
const el = id => document.getElementById(id)
const workspace = B.inject('workspace', {
  toolbox: install(B), media:'node_modules/blockly/media/', sounds:false,
  grid:{spacing:22,length:2,colour:'#cfdae5',snap:true},
  zoom:{controls:true,wheel:true,startScale:0.9,minScale:0.3,maxScale:1.8},
  move:{scrollbars:true,drag:true}, trashcan:true,
  theme:B.Theme.defineTheme('wmx', {base:B.Themes.Classic,
    componentStyles:{workspaceBackgroundColour:'#f6f9fc'}})
})
const serializer = B.serialization.workspaces
const state = () => JSON.stringify(serializer.save(workspace), null, 2)
let dirty = false
function update() {
  let code = '', message = 'ブラウザでは実行しません。専用の Simulation で確認してください。'
  try { code = generate(workspace) } catch (error) { message = error.message }
  el('count').textContent = workspace.getAllBlocks(false).length + ' ブロック'
  el('code').textContent = code
  el('notice').textContent = message
  el('notice').classList.toggle('error', !code)
  el('copy').disabled = el('download').disabled = !code
}
function replace(data) {
  if (dirty && !confirm('編集中のブロックを置き換えますか？')) return
  const before = serializer.save(workspace)
  try {
    if (!data?.blocks?.blocks?.length) throw Error('ブロックがありません')
    serializer.load(data, workspace)
  } catch (error) {
    serializer.load(before, workspace)
    throw error
  }
  workspace.clearUndo()
  workspace.scrollCenter()
  dirty = false
  update()
}
workspace.addChangeListener(event => {
  if (event.isUiEvent || !event.recordUndo) return
  dirty = true
  update()
})
new ResizeObserver(() => B.svgResize(workspace)).observe(el('workspace'))
el('reset').onclick = () => replace(structuredClone(examples[el('sample').value]))
el('fit').onclick = () => workspace.zoomToFit()
el('load').onclick = () => el('file').click()
el('file').onchange = async event => {
  const file = event.target.files[0]
  if (!file) return
  try { replace(JSON.parse(await file.text())) }
  catch (error) { alert('読み込み失敗 ' + error.message) }
  event.target.value = ''
}
function download(name, text) {
  const a = document.createElement('a')
  a.href = URL.createObjectURL(new Blob([text], {type:'text/plain;charset=utf-8'}))
  a.download = name
  a.click()
  setTimeout(() => URL.revokeObjectURL(a.href), 1000)
}
el('save').onclick = () => { download('wmx3.json', state()); dirty = false }
el('download').onclick = () => download('wmx3.py', generate(workspace))
el('copy').onclick = async () => {
  try {
    await navigator.clipboard.writeText(generate(workspace))
    el('copy').textContent = 'コピー済み'
    setTimeout(() => { el('copy').textContent = 'コピー' }, 1500)
  } catch { el('notice').textContent = 'コードを選択してコピーしてください。' }
}
el('reset').click()
