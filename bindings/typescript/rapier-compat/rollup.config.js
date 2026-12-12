import commonjs from "@rollup/plugin-commonjs";
import {nodeResolve} from "@rollup/plugin-node-resolve";
import typescript from "@rollup/plugin-typescript";
import terser from "@rollup/plugin-terser";
import path from "path";
import {base64} from "rollup-plugin-base64";
import copy from "rollup-plugin-copy";
import filesize from "rollup-plugin-filesize";

const config = (dim, features_postfix) => {
    const pkgDir = `builds/${features_postfix}/pkg`;
    const distDir = `${pkgDir}/dist`;
    return {
        input: `builds/${features_postfix}/gen${dim}/rapier.ts`,
        output: [
            {
                file: `${distDir}/rapier.mjs`,
                format: "es",
                sourcemap: true,
                exports: "named",
            },
            {
                file: `${distDir}/rapier.cjs`,
                format: "cjs",
                sourcemap: true,
                exports: "named",
            },
        ],
        plugins: [
            copy({
                targets: [
                    {
                        src: `builds/${features_postfix}/wasm-build/package.json`,
                        dest: pkgDir,
                        transform(content) {
                            let config = JSON.parse(content.toString());
                            config.name = `@dimforge/rapier${features_postfix}-compat`;
                            config.description +=
                                " Compatibility package with inlined webassembly as base64.";
                            config.types = "dist/rapier.d.ts";
                            config.main = "dist/rapier.cjs";
                            config.module = "dist/rapier.mjs";
                            config.exports = {
                                ".": {
                                    types: "./dist/rapier.d.ts",
                                    require: "./dist/rapier.cjs",
                                    import: "./dist/rapier.mjs",
                                },
                            };
                            // delete config.module;
                            config.files = ["dist"];
                            // The base manifest's `sideEffects: ["./*.js"]` matches
                            // nothing (the bundles are .cjs/.mjs), which bundlers already
                            // treat as "no side effects"; say so explicitly.
                            config.sideEffects = false;
                            return JSON.stringify(config, undefined, 2);
                        },
                    },
                    {
                        src: `../builds/rapier${features_postfix}/LICENSE`,
                        dest: pkgDir,
                    },
                    {
                        src: `../builds/rapier${features_postfix}/README.md`,
                        dest: pkgDir,
                    },
                ],
            }),
            base64({include: "**/*.wasm"}),
            terser(),
            nodeResolve(),
            commonjs(),
            typescript({
                tsconfig: path.resolve(
                    __dirname,
                    `builds/${features_postfix}/tsconfig.pkg.json`,
                ),
                sourceMap: true,
                inlineSources: true,
            }),
            filesize(),
        ],
    };
};

const selectedVariants = process.env.RAPIER_COMPAT_VARIANTS?.split(/\s+/);

export default [
    ["2d", "2d"],
    ["2d", "2d-deterministic"],
    ["2d", "2d-simd"],
    ["3d", "3d"],
    ["3d", "3d-deterministic"],
    ["3d", "3d-simd"],
].filter(([, variant]) => !selectedVariants || selectedVariants.includes(variant))
    .map(([dim, variant]) => config(dim, variant));
