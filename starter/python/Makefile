.PHONY: build run clean test unit visualizer
build:
	python3 -m compileall -q src
run:
	python3 src/main.py
# Your own tests in tests/ (tests/README.md): start `make run` first.
test:
	@python3 tests/run_tests.py $(TESTS)
# Offline math checks only (no runtime needed).
unit:
	@python3 tests/run_tests.py test_jacobian_math.py test_linalg.py test_step_math.py test_solve_math.py
# Browser visualizer (mutation challenge): start `make run` first, then open the printed address.
visualizer:
	python3 visualizer/server.py
clean:
	find src tests visualizer -type d -name __pycache__ -exec rm -rf {} +
