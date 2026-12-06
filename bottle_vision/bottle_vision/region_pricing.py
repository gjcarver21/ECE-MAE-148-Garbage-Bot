import json
import math
import urllib.request

# Statutory single plastic-bottle deposit refund rates (USD) for US bottle-bill states
US_STATE_BOTTLE_USD = {
    'US-CA': (0.05, 'CA CRV'),
    'US-CT': (0.10, 'CT Deposit'),
    'US-HI': (0.05, 'HI-5 Deposit'),
    'US-IA': (0.05, 'IA Deposit'),
    'US-ME': (0.05, 'ME Deposit'),
    'US-MA': (0.05, 'MA Deposit'),
    'US-MI': (0.10, 'MI Deposit'),
    'US-NY': (0.05, 'NY Deposit'),
    'US-OR': (0.10, 'OR Deposit'),
    'US-VT': (0.05, 'VT Deposit'),
}

# International plastic bottle deposit systems: country_code -> (local_amount, currency, label)
INTL_BOTTLE_LOCAL = {
    'DE': (0.25, 'EUR', 'DE Pfand'),
    'NL': (0.15, 'EUR', 'NL Statiegeld'),
    'FI': (0.15, 'EUR', 'FI Deposit'),
    'AT': (0.25, 'EUR', 'AT Pfand'),
    'IE': (0.15, 'EUR', 'IE Re-turn'),
    'SK': (0.15, 'EUR', 'SK Deposit'),
    'EE': (0.10, 'EUR', 'EE Deposit'),
    'LT': (0.10, 'EUR', 'LT Deposit'),
    'LV': (0.10, 'EUR', 'LV Deposit'),
    'HU': (50.0, 'HUF', 'HU MOHU'),
    'RO': (0.50, 'RON', 'RO SGR'),
    'NO': (2.00, 'NOK', 'NO Pant'),
    'SE': (1.00, 'SEK', 'SE Pant'),
    'DK': (1.00, 'DKK', 'DK Pant'),
    'IS': (20.0, 'ISK', 'IS Deposit'),
    'AU': (0.10, 'AUD', 'AU CDS'),
    'CA': (0.10, 'CAD', 'CA Deposit'),
}

# Regional copper scrap yard payout multiplier vs COMEX spot (#2 copper scrap ~75-82% of spot)
US_STATE_COPPER_MULT = {
    'US-CA': 0.80,
    'US-TX': 0.78,
    'US-NY': 0.80,
    'US-OR': 0.79,
    'US-WA': 0.79,
    'US-MI': 0.81,
    'US-OH': 0.81,
    'US-IL': 0.80,
}

FALLBACK_FX_TO_USD = {
    'USD': 1.0,
    'EUR': 1.08,
    'CAD': 0.73,
    'AUD': 0.65,
    'NOK': 0.093,
    'SEK': 0.095,
    'DKK': 0.145,
    'ISK': 0.0072,
    'HUF': 0.0027,
    'RON': 0.217,
}

SCRAP_PET_BOTTLE_USD = 0.01
FALLBACK_COPPER_SPOT_USD_LB = 5.00
DEFAULT_COPPER_PIECE_LBS = 0.25  # ~113 g copper scrap piece


def _http_get_json(url, timeout=5.0, ua='UCSD-ECE148-GarbageBot/1.0'):
    req = urllib.request.Request(url, headers={'User-Agent': ua})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode('utf-8'))


def _fx_to_usd(currency, timeout=4.0):
    currency = currency.upper()
    if currency == 'USD':
        return 1.0
    try:
        data = _http_get_json(f'https://open.er-api.com/v6/latest/{currency}', timeout=timeout)
        rate = data.get('rates', {}).get('USD')
        if rate is not None and float(rate) > 0:
            return float(rate)
    except Exception:
        pass
    return FALLBACK_FX_TO_USD.get(currency, 1.0)


def fetch_copper_spot_usd_lb(timeout=4.0):
    """Fetch live COMEX Copper Futures (HG=F) spot price in USD per lb."""
    try:
        url = 'https://query1.finance.yahoo.com/v8/finance/chart/HG=F?interval=1d&range=1d'
        d = _http_get_json(url, timeout=timeout, ua='Mozilla/5.0')
        price = d['chart']['result'][0]['meta'].get('regularMarketPrice')
        if price is not None and float(price) > 0:
            return float(price), True
    except Exception:
        pass
    return FALLBACK_COPPER_SPOT_USD_LB, False


def reverse_geocode(lat=None, lon=None, timeout=5.0):
    """Reverse-geocode (lat, lon) online. If lat/lon are None, uses IP geolocation."""
    has_coords = (
        lat is not None
        and lon is not None
        and not math.isnan(lat)
        and not math.isnan(lon)
    )
    if has_coords:
        url = (
            f'https://api.bigdatacloud.net/data/reverse-geocode-client'
            f'?latitude={lat:.6f}&longitude={lon:.6f}&localityLanguage=en'
        )
    else:
        url = 'https://api.bigdatacloud.net/data/reverse-geocode-client?localityLanguage=en'

    try:
        d = _http_get_json(url, timeout=timeout)
        country = (d.get('countryCode') or '').upper()
        sub_code = (d.get('principalSubdivisionCode') or '').upper()
        sub_name = d.get('principalSubdivision') or ''
        city = d.get('city') or d.get('locality') or ''
        if country:
            return {
                'country_code': country,
                'subdivision_code': sub_code,
                'subdivision_name': sub_name,
                'city': city,
                'source': 'GPS' if has_coords else 'IP',
            }
    except Exception:
        pass

    if has_coords:
        try:
            nom_url = (
                f'https://nominatim.openstreetmap.org/reverse'
                f'?format=jsonv2&lat={lat:.6f}&lon={lon:.6f}&accept-language=en'
            )
            d = _http_get_json(nom_url, timeout=timeout)
            addr = d.get('address', {})
            country = (addr.get('country_code') or '').upper()
            sub_code = (addr.get('ISO3166-2-lvl4') or '').upper()
            sub_name = addr.get('state') or addr.get('region') or ''
            city = addr.get('city') or addr.get('town') or addr.get('village') or ''
            if country:
                return {
                    'country_code': country,
                    'subdivision_code': sub_code,
                    'subdivision_name': sub_name,
                    'city': city,
                    'source': 'GPS-OSM',
                }
        except Exception:
            pass

    return None


def lookup_region_pricing(lat=None, lon=None, copper_piece_lbs=DEFAULT_COPPER_PIECE_LBS, timeout=5.0):
    """Return regional pricing in USD for plastic bottles (white) and copper scrap (blue)."""
    geo = reverse_geocode(lat, lon, timeout=timeout)
    copper_spot, copper_live = fetch_copper_spot_usd_lb(timeout=timeout)

    if geo is None:
        copper_usd = round(copper_spot * 0.80 * copper_piece_lbs, 2)
        return {
            'region_label': 'California, US (offline fallback)',
            'subdivision_code': 'US-CA',
            'country_code': 'US',
            'bottle_usd': 0.05,
            'copper_usd': copper_usd,
            'copper_spot_usd_lb': round(copper_spot, 2),
            'copper_live': copper_live,
            'program': 'CA CRV',
            'source': 'OFFLINE',
        }

    country = geo['country_code']
    sub_code = geo['subdivision_code']
    sub_name = geo['subdivision_name']
    city = geo['city']

    parts = [p for p in (city, sub_name, country) if p]
    region_label = ', '.join(parts) if parts else country

    # 1. Plastic bottle deposit (white)
    if country == 'US':
        if sub_code in US_STATE_BOTTLE_USD:
            bottle_usd, program = US_STATE_BOTTLE_USD[sub_code]
        else:
            bottle_usd, program = SCRAP_PET_BOTTLE_USD, 'US PET Scrap'
    elif country == 'CA' and sub_code == 'CA-ON':
        bottle_usd, program = SCRAP_PET_BOTTLE_USD, 'ON PET Scrap'
    elif country in INTL_BOTTLE_LOCAL:
        local_amt, ccy, program = INTL_BOTTLE_LOCAL[country]
        fx = _fx_to_usd(ccy, timeout=timeout)
        bottle_usd = round(local_amt * fx, 2)
        program = f'{program} ({local_amt:g} {ccy})'
    else:
        bottle_usd, program = SCRAP_PET_BOTTLE_USD, 'Global PET Scrap'

    # 2. Copper scrap value (blue) based on live COMEX spot + regional scrap payout factor
    if country == 'US':
        cu_mult = US_STATE_COPPER_MULT.get(sub_code, 0.78)
    elif country in ('DE', 'NL', 'AT', 'SE', 'NO', 'DK', 'FI', 'CA', 'AU', 'GB', 'JP'):
        cu_mult = 0.79
    else:
        cu_mult = 0.75
    copper_usd = round(copper_spot * cu_mult * copper_piece_lbs, 2)

    return {
        'region_label': region_label,
        'subdivision_code': sub_code or country,
        'country_code': country,
        'bottle_usd': round(float(bottle_usd), 2),
        'copper_usd': copper_usd,
        'copper_spot_usd_lb': round(copper_spot, 2),
        'copper_live': copper_live,
        'program': program,
        'source': geo['source'],
    }
