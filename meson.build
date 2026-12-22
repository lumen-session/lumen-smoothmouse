project('lumen-smoothmouse', 'c', version: '3.7', license: 'GPL-2.0-or-later',
  meson_version: '>= 0.62', default_options: ['buildtype=debugoptimized', 'warning_level=2'])

# The pointer, steadied: it takes the mice (evdev) and gives the session a
# virtual one (uinput), so it is a system service.
cc = meson.get_compiler('c')
prefix = get_option('prefix')
smoothmouse_opt = get_option('smoothmouse').require(
  host_machine.system() == 'linux' and cc.has_header('linux/uinput.h'),
  error_message: 'lumen-smoothmouse needs Linux (evdev and uinput)')
if smoothmouse_opt.allowed()
  executable('lumen-smoothmouse', 'tools/lumen-smoothmouse/lumen-smoothmouse.c',
             dependencies: cc.find_library('m'), install: true)
  systemd = dependency('systemd', required: false)
  unitdir = systemd.found() and prefix == '/usr' ? \
    systemd.get_variable('systemdsystemunitdir') : prefix / 'lib' / 'systemd' / 'system'
  configure_file(input: 'data/lumen-smoothmouse.service.in',
                 output: 'lumen-smoothmouse.service',
                 configuration: {'bindir': prefix / get_option('bindir')},
                 install_dir: unitdir)
endif

# The buttons, on pipes: opens no device
if smoothmouse_opt.allowed()
  test('buttons', executable('buttons-test', 'tests/unit/buttons.c',
                             dependencies: cc.find_library('m'), build_by_default: false))
endif
