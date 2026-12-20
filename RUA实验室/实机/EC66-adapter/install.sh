#!/bin/bash
set -euo pipefail
cd "$HOME/Andy/RUA"
source ./env.sh
cd "$RUA_ROOT"
uv pip install --python "$VIRTUAL_ENV/bin/python" --target "$RUA_ROOT/.runtime/ec66-deps" --no-deps -r ec66_adapter/requirements.txt
printf '%s\n' "$RUA_ROOT/.runtime/ec66-deps" > "$VIRTUAL_ENV/lib/python3.11/site-packages/andy_ec66.pth"
link=ORA/ora/environment/backends/ec66
test -d "$link" && test ! -L "$link" || { echo "Check out the local ec66 branch first"; exit 1; }
diff -qr --exclude=__pycache__ "$link" ec66_adapter/ec66
if ! grep -q '^export ORA_CELL=' env.sh; then
    echo 'export ORA_CELL="$RUA_ROOT/ec66_adapter/configs/replay.yaml"' >> env.sh
fi
export ORA_CELL="$RUA_ROOT/ec66_adapter/configs/replay.yaml"
cd ORA
python -B -m pytest -q -p no:cacheprovider ../ec66_adapter/tests
