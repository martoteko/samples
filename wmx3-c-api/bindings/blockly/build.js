import {build} from 'esbuild'
import {mkdirSync, cpSync, readFileSync, writeFileSync} from 'node:fs'

mkdirSync('dist', {recursive:true})
await build({entryPoints:['editor.js'], bundle:true, outfile:'dist/editor.js', format:'iife'})
for (const path of ['style.css','Blockly-LICENSE.txt','node_modules/blockly/blockly_compressed.js',
  'node_modules/blockly/msg/ja.js','node_modules/blockly/media']) {
  cpSync(path, 'dist/' + path, {recursive:true})
}
writeFileSync('dist/index.html', readFileSync('index.html','utf8').replace('type="module" ', ''))
writeFileSync('dist/NOTICE.txt', 'Blockly 12.5.1, Copyright Google LLC and Blockly contributors. Apache License 2.0. https://github.com/google/blockly\n')
