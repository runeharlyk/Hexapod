import js from '@eslint/js'
import prettier from 'eslint-config-prettier'
import svelte from 'eslint-plugin-svelte'
import { defineConfig, globalIgnores } from 'eslint/config'
import globals from 'globals'
import ts from 'typescript-eslint'

export default defineConfig(
  globalIgnores([
    'build/',
    '.svelte-kit/',
    'package/',
    '.tmp/',
    'test-results/',
    'src/lib/simulation/virtual-robot/virtual_robot.mjs'
  ]),
  js.configs.recommended,
  ts.configs.recommended,
  svelte.configs.recommended,
  prettier,
  {
    languageOptions: {
      globals: { ...globals.browser, ...globals.node }
    },
    // eslint-plugin-svelte 3 added these to its recommended set; here they flag only external links, links already
    // built with resolve(), collections that are not meant to be reactive, and the renderer's own canvas.
    rules: {
      'svelte/no-navigation-without-resolve': 'off',
      'svelte/prefer-svelte-reactivity': 'off',
      'svelte/no-dom-manipulating': 'off',
      'svelte/prefer-writable-derived': 'off'
    }
  },
  {
    files: ['**/*.svelte', '**/*.svelte.ts'],
    languageOptions: {
      parserOptions: { parser: ts.parser, extraFileExtensions: ['.svelte'] }
    }
  },
  {
    files: ['**/*.svelte'],
    // This parser does not see a component's `generics` and reports them as undefined, while svelte-check type-checks
    // every name; typescript-eslint advises against no-undef in TypeScript for that reason.
    rules: {
      'no-undef': 'off'
    }
  }
)
