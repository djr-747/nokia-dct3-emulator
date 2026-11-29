// Native WAP content helper. Fetches and compiles pages on this machine,
// then writes one media type line followed by the binary reply body.
// Usage: node tools/wapgw-cli.mjs <uri> [deck-byte-limit]
import { compileDeck, DECK_LIMIT, PAGE_PARAM, servePage, splitPage, WSP_CT_WMLC } from './wapfetch.mjs';

const [uri, byteLimit] = process.argv.slice(2);
if (!uri) {
  process.stderr.write('usage: wapgw-cli.mjs <uri> [deck-byte-limit]\n');
  process.exit(2);
}

const log = line => process.stderr.write(line + '\n');
const home = process.env.WAPGW;
const { base, page } = splitPage(uri);
const isHome = /^https?:\/\/a\.com\/?$/i.test(base);
let reply;
if (isHome && home && home !== '1') {
  const target = new URL(/^https?:\/\//i.test(home) ? home : 'http://' + home);
  if (page > 1) target.searchParams.set(PAGE_PARAM, String(page));
  reply = servePage(target.href, log, Number(byteLimit) || DECK_LIMIT);
} else if (isHome) {
  reply = {
    ct: WSP_CT_WMLC,
    body: compileDeck('DCT3 WAP', [
      { t: 'link', href: 'http://info.cern.ch/', label: 'The first website' },
      { t: 'br' },
      { t: 'link', href: 'https://text.npr.org/', label: 'NPR News (text)' },
    ]),
  };
} else {
  reply = servePage(uri, log, Number(byteLimit) || DECK_LIMIT);
}

const { ct, ctText, body } = reply;
if (!body?.length) process.exit(1);
// The transcoder sets ct=0 when asked to send a vendor type as text.
// The WSP transport sends its compact code for all well-known types.
const mediaType = ct ? `0x${ct.toString(16).padStart(2, '0')}` : ctText;
if (!mediaType || !/^[!-~]{1,127}$/.test(mediaType)) process.exit(1);
process.stdout.write(`ct: ${mediaType}\n`);
process.stdout.write(body);
