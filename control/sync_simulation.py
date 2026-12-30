"""Embed the current model and physics in the offline HTML. No server required."""
from pathlib import Path
import re
root=Path(__file__).resolve().parents[1]
sim=root/'simulation'
html=(sim/'OPEN_SIMULATION.html').read_text(encoding='utf-8')
scripts=list(re.finditer(r'<script>(.*?)</script>',html,re.S))
assert len(scripts)==4, 'Expected model, sequence, physics and UI inline scripts'
for index,name in reversed(list(enumerate(['model.js','sequence_model.js','physics.js']))):
    m=scripts[index];html=html[:m.start(1)]+(sim/name).read_text(encoding='utf-8')+html[m.end(1):]
(sim/'OPEN_SIMULATION.html').write_text(html,encoding='utf-8')
print('Offline HTML synchronized')
