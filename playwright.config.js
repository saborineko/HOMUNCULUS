import {defineConfig} from '@playwright/test';
const base=(process.env.HOMUNCULUS_URL||'http://127.0.0.1:4173').replace(/\/$/,'')+'/';
export default defineConfig({testDir:'./tests',testMatch:'**/*.spec.js',timeout:180000,workers:1,use:{baseURL:base,viewport:{width:1440,height:1100},launchOptions:{args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']}},webServer:process.env.HOMUNCULUS_URL?undefined:{command:'node tests/server.mjs',url:'http://127.0.0.1:4173',reuseExistingServer:true},reporter:'list'});
