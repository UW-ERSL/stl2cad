import sys

if len(sys.argv) > 1:
    from to2cad.cli import main
else:
    from to2cad.gui import main

main()
