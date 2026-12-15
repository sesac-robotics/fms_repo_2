from live_phase import Phase
p=Phase(0,20,10)
assert not p.expired(19) and p.ready_at is None
p.ready(19)
assert not p.expired(28) and p.expired(29)
try:
    Phase(0,20,10).ready(20)
except TimeoutError:
    pass
else:
    raise AssertionError('Startup must be bounded')
print('startup and measurement windows independently bounded')
