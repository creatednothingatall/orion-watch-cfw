name: Build and Release DIONOS OTA

on:
  push:
    branches: [main]
    paths:
      - '**/main.cpp'
  workflow_dispatch:

permissions:
  contents: write

concurrency:
  group: dionos-release
  cancel-in-progress: false

jobs:
  build:
    runs-on: ubuntu-latest
    steps:
      - uses: actions/checkout@v4
        with:
          fetch-depth: 0

      - name: Read version from code
        id: verc
        env:
          GH_TOKEN: ${{ secrets.GITHUB_TOKEN }}
        run: |
          MAIN_CPP=$(find . -name main.cpp -not -path './.pio/*' | head -n 1)
          echo "main_cpp=$MAIN_CPP" >> "$GITHUB_OUTPUT"
          VER=$(grep -m1 '#define FW_VERSION' "$MAIN_CPP" | sed 's/.*"\(.*\)".*/\1/')
          echo "version=$VER" >> "$GITHUB_OUTPUT"
          echo "tag=v$VER" >> "$GITHUB_OUTPUT"
          echo "Found DIONOS v$VER in $MAIN_CPP"
          if gh release view "v$VER" >/dev/null 2>&1; then
            echo "publish=false" >> "$GITHUB_OUTPUT"
            echo "Release v$VER already exists, building only."
          else
            echo "publish=true" >> "$GITHUB_OUTPUT"
            echo "Release v$VER is new, will publish."
          fi

      - uses: actions/setup-python@v5
        with:
          python-version: '3.11'

      - uses: actions/cache@v4
        with:
          path: |
            ~/.platformio
            .pio
          key: pio-${{ runner.os }}-${{ hashFiles('platformio.ini') }}

      - run: pip install --upgrade platformio esptool

      - run: pio run -e orion_s3

      - name: Merge firmware
        run: |
          esptool.py --chip esp32s3 merge_bin \
            -o firmware-merged.bin \
            --flash_mode dio --flash_freq 80m --flash_size 4MB \
            0x0 .pio/build/orion_s3/bootloader.bin \
            0x8000 .pio/build/orion_s3/partitions.bin \
            0xe000 ~/.platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin \
            0x10000 .pio/build/orion_s3/firmware.bin

      - run: cp .pio/build/orion_s3/firmware.bin firmware.bin

      - name: Release notes
        run: |
          {
            echo "## What's changed"
            echo ""
            sed -n '1,/^#include/p' "${{ steps.ver.outputs.main_cpp }}" | grep '^//' | sed 's|^// \{0,1\}||' | tail -n +2
          } > release_notes.md
          cat release_notes.md

      - name: Publish release
        if: steps.ver.outputs.publish == 'true'
        env:
          GH_TOKEN: ${{ secrets.GITHUB_TOKEN }}
        run: |
          gh release create "${{ steps.ver.outputs.tag }}" firmware.bin firmware-merged.bin \
            --title "DIONOS ${{ steps.ver.outputs.tag }}" \
            --notes-file release_notes.md \
            --target "$GITHUB_SHA"

      - name: Already released
        if: steps.ver.outputs.publish != 'true'
        run: |
          echo "Built OK. v${{ steps.ver.outputs.version }} is already released,"
          echo "so nothing was published. Bump FW_VERSION in main.cpp to release."
