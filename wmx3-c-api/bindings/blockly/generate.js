import * as Blockly from 'blockly'
import {examples, generate, install} from './blocks.js'
import {readFileSync} from 'node:fs'

install(Blockly)
const workspace = new Blockly.Workspace()
const name = process.argv[2] || 'status'
const state = Object.hasOwn(examples, name) ? examples[name] : JSON.parse(readFileSync(name, 'utf8'))
Blockly.serialization.workspaces.load(state, workspace)
process.stdout.write(generate(workspace))
