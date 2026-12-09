from types import SimpleNamespace as NS

from mongla_manager.srot_format import reported_firmware_identity


def test_stock_hengla_product_tag_is_not_build_identity():
    observed = reported_firmware_identity(
        NS(flight_custom_version=list(b'HENGLA\x00\x00'), flight_sw_version=131072))
    assert observed == {
        'software_version_packed': 131072, 'custom_tag': 'HENGLA',
        'custom_hex': '48454e474c410000', 'identity_schema': None,
        'build_id': None, 'exact_build_verified': False,
    }


def test_missing_and_malformed_data_are_not_asserted_as_identity():
    for value in (None, [], [999], b'\x00' * 8, b'123456789'):
        observed = reported_firmware_identity(NS(flight_custom_version=value))
        assert observed['software_version_packed'] is None
        assert observed['custom_tag'] is None
        assert observed['custom_hex'] is None
        assert observed['exact_build_verified'] is False


def test_binary_custom_data_retained_but_not_attested():
    observed = reported_firmware_identity(NS(flight_custom_version=b'\xff\x01'))
    assert observed['custom_hex'] == 'ff01'
    assert observed['custom_tag'] is None
    assert observed['exact_build_verified'] is False
