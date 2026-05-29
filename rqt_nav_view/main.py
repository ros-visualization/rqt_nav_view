import sys

from rqt_gui.main import Main


def main():
    app = Main()
    sys.exit(app.main(
        sys.argv, standalone='rqt_nav_view.nav_view_plugin.NavViewPlugin'))


if __name__ == '__main__':
    main()
