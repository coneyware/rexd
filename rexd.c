/*
 * rexd.c -- 最小のリモートコマンド実行デーモン (Human68k + xip.x)
 *
 * 動作:
 *   usage: rexd -a <IPv4> [port]   (既定 7008)
 *   listen -> accept をループし、1 接続ずつ相手をする。
 *   接続元が -a で指定したアドレス以外なら画面に出して即切る。
 *   認証は無く、守りはこの送信元アドレスの照合だけ (通れば誰でも任意のコマンドを
 *   打てる)。信頼できる閉じたネットワークでだけ使うこと。
 *   接続したら "rexd> " を送り、LF 区切りで 1 行ずつコマンドを受ける。
 *     bye        その接続だけ閉じる
 *     shutdown   接続も listen ソケットも閉じて rexd を終了する
 *     cd [path]  rexd 自身のカレントを変える (子プロセスでやっても残らないので内部処理)
 *                引数無しは現在のディレクトリを返す
 *     put <path> <size>
 *                ファイルを受け取る。"ready" を返したら相手はちょうど <size> バイトを
 *                生で送る。受け終えたら "ok <size> <crc32 16 進 8 桁>" を返す
 *     get <path> "size <N>" を返し、続けて N バイトを生で送り、"ok <N> <crc32>" を返す
 *     それ以外   system() で COMMAND.X に渡し、標準出力と標準エラー出力を TMPFILE に
 *                落として中身を送り返す。最後に "[exit N]" を付ける
 *   無通信 300 秒、または相手が閉じたら次の accept へ戻る。
 *   デーモンを止めるのは shutdown コマンドだけ (accept 中は HELP キー)。
 *   rexd 側から切るとき (bye / shutdown / 無通信 / 拒否 / 送信や転送の失敗) は
 *   shutdown(cs, 2) で abort (RST) してから close する。普通の close() で FIN を出して
 *   閉じに行くと、xip はその 0.5〜3 秒後に実機ごと固まる (実機で確認。
 *   TIME_WAIT のあたりで死んでいるらしい)。相手が先に閉じたときだけ普通に close する。
 *
 * 注意:
 *   - fork/exec/popen は無い。system() は libx68k の実装で、
 *     getenv("SHELL") (無ければ "command.x") + " " + 引数 を DOS _EXEC に渡す。
 *     "/C" は付けてくれないのでこちらで付ける。合計 255 バイト超は -1 (E2BIG)。
 *   - コマンドの実行中は read も poll もしない (シングルタスク)。
 *     キー入力を待つコマンドを打つと実機側で固まるので注意。
 *     "<NUL" を付けても防げない (実機で確認)。
 *     引数無しの DATE は固まったままで、実機のキーボードからも抜けられなくなる。
 *   - TMPFILE は "A:\<実行ファイル名>_<PSP アドレス>.TMP" (make_tmpname)。
 *     プロセスごとに名前が違い、残ったときにどのプログラムの物か分かる。
 *   - rexd の中から rexd を起動すると、子のログ (子の標準出力 = 親の TMPFILE) が、
 *     子で put したファイルの途中に混ざる。子の終了時に「ファイル共有違反」の白帯も出る。
 *     TMPFILE の名前が親子で別でも起きる (実機で確認。原因は未調査)。入れ子で使わないこと。
 *   - 固まってリセットすると書きかけの TMPFILE が残る。名前は起動ごとに変わり得るので
 *     自動では消さない (動いている別の rexd の TMPFILE を消しかねない)。手で消すこと。
 *     固定名だった頃、残ったものを消す所で「ディスクの管理領域が破壊されています」の
 *     白帯が出たことがある。
 *   - 出力は、rexd 自身のハンドル 1 / 2 を DOS _DUP0 で TMPFILE に付け替えてから
 *     system() を呼んで取る (子は標準ハンドルを引き継ぐ)。標準エラー出力も取れる。
 *     コマンド行に ">" を付ける方式ではないので、コマンド側にリダイレクトを書いてもよい。
 *     _DUP0 は複製ではなく付け替えなので、付け替え中に元のハンドルを閉じてはいけない。
 *   - put は先に <path> を O_TRUNC で開く。途中で失敗すると書きかけを消すので、
 *     上書きだった場合は元のファイルも失われる。
 *   - put / get の途中で失敗したら接続ごと切る (データの残りがストリームに混ざって
 *     行の区切りが分からなくなるため)。
 *   - ftp.x は xip 上でデータ未着のまま受信を打ち切る (0 バイトになる) ので使えない。
 *     ファイル転送はこの put / get で行う (クライアントは同梱の x68put.py)。
 *   - printf 系は使わない (newlib の分で .x が +45KB になるため)。
 *     write(1/2, ...) ベースの小さな出力関数を自前で持つ。
 *   - ソースは UTF-8 + LF。メッセージは ASCII のみ (cp932 変換の影響を受けない)。
 *
 * ビルド:
 *   elf2x68k (m68k-xelf-gcc + libsocket) を使う。
 *   make  (-> rexd.x)
 *   手で打つなら  m68k-xelf-gcc -O2 -Wall -s -o rexd.x rexd.c -lsocket
 */
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <poll.h>
#include <x68k/dos.h>
#include <x68k/iocs.h>

#define DEFAULT_PORT 7008
#define BUFSZ        256
#define LINE_LIMIT   200        /* 1 行 (コマンド) の上限バイト数 */
#define IDLE_LIMIT   300        /* 無通信で接続を切るまでの秒数 */
#define XFER_BUFSZ   4096       /* put / get の 1 回の read/write 量 */
#define XFER_TIMEOUT 30         /* put の受信中、これだけ無通信なら打ち切る (秒) */

/* コマンド出力の一時ファイル。起動時に make_tmpname() で
 * "A:\<実行ファイル名>_<PSP アドレス 16 進 8 桁>.TMP" にする (プロセスごとに一意) */
static char tmppath[3 + 9 + 1 + 8 + 4 + 1];
#define TMPFILE      tmppath
#define PROMPT       "rexd> "

#ifndef O_BINARY
#define O_BINARY 0
#endif

/* 1 行を処理した結果 */
#define ACT_CONT     0          /* 続ける */
#define ACT_BYE      1          /* この接続を閉じる */
#define ACT_SHUTDOWN 2          /* rexd を終了する */
#define ACT_ERROR    3          /* send / 転送に失敗した。接続を閉じる */

static char xbuf[XFER_BUFSZ];           /* put / get 用 */
static unsigned long crc_table[256];    /* CRC-32 (zlib と同じ 0xEDB88320) */

/* ---- printf を使わない小さな出力関数 ---- */

static void
put_buf (int fd, const char *s, int len)
{
  while (len > 0)
    {
      int n = write (fd, s, len);
      if (n <= 0)
        return;
      s += n;
      len -= n;
    }
}

static void
put_str (int fd, const char *s)
{
  put_buf (fd, s, strlen (s));
}

/* v を 10 進にして buf に書き、文字数を返す (NUL 終端する。buf は 12 バイト以上) */
static int
fmt_dec (char *buf, long v)
{
  char tmp[12];
  char *p = tmp + sizeof (tmp);
  unsigned long u = (v < 0) ? -(unsigned long) v : (unsigned long) v;
  int len;

  do
    {
      *--p = '0' + (u % 10);
      u /= 10;
    }
  while (u != 0);
  if (v < 0)
    *--p = '-';
  len = tmp + sizeof (tmp) - p;
  memcpy (buf, p, len);
  buf[len] = '\0';
  return len;
}

static void
put_dec (int fd, long v)
{
  char tmp[12];

  put_buf (fd, tmp, fmt_dec (tmp, v));
}

/* v を 16 進 8 桁 (小文字) にして buf に書く (NUL 終端。buf は 9 バイト以上) */
static void
fmt_hex8 (char *buf, unsigned long v)
{
  int i;

  for (i = 7; i >= 0; i--)
    {
      buf[i] = "0123456789abcdef"[v & 15];
      v >>= 4;
    }
  buf[8] = '\0';
}

/* 一時ファイル名を作る。実行ファイル名 (拡張子を除いた最大 9 文字) と、自分の PSP の
 * アドレスを入れる。PSP は動いているプロセスごとに違うので、rexd の中から rexd を起動
 * しても親子で名前がぶつからない。リセットで残ったときも、どのプログラムの残りか分かる。
 * 名前部分は 9 + 1 + 8 = 18 文字で、Human68k の 18+3 に収まる */
static void
make_tmpname (void)
{
  struct dos_psp *psp = _dos_getpdb ();
  const char *name = psp->exe_name;
  char *p = tmppath;
  unsigned long v = (unsigned long) psp;
  int i;

  memcpy (p, "A:\\", 3);
  p += 3;
  for (i = 0; i < 9 && name[i] != '\0' && name[i] != '.'; i++)
    *p++ = name[i];
  if (i == 0)
    {
      memcpy (p, "REXD", 4);
      p += 4;
    }
  *p++ = '_';
  for (i = 7; i >= 0; i--)
    {
      p[i] = "0123456789ABCDEF"[v & 15];
      v >>= 4;
    }
  p += 8;
  strcpy (p, ".TMP");
}

/* 10 進の非負整数。駄目なら -1 (上限は 2^31 未満) */
static long
parse_size (const char *s)
{
  long v = 0;

  if (*s == '\0')
    return -1;
  for (; *s; s++)
    {
      if (*s < '0' || *s > '9')
        return -1;
      if (v > (0x7fffffffL - 9) / 10)
        return -1;
      v = v * 10 + (*s - '0');
    }
  return v;
}

static void
crc_init (void)
{
  unsigned long c;
  int i, k;

  for (i = 0; i < 256; i++)
    {
      c = i;
      for (k = 0; k < 8; k++)
        c = (c & 1) ? (c >> 1) ^ 0xEDB88320UL : (c >> 1);
      crc_table[i] = c;
    }
}

/* crc は ~0 から始め、最後に ~ を取る */
static unsigned long
crc_update (unsigned long crc, const char *p, int len)
{
  while (len-- > 0)
    crc = crc_table[(crc ^ (unsigned char) *p++) & 0xff] ^ (crc >> 8);
  return crc;
}

static int
parse_port (const char *s)
{
  int v = 0;

  if (*s == '\0')
    return -1;
  for (; *s; s++)
    {
      if (*s < '0' || *s > '9')
        return -1;
      v = v * 10 + (*s - '0');
      if (v > 65535)
        return -1;
    }
  return (v == 0) ? -1 : v;
}

/* "a.b.c.d" (各 0〜255 の 10 進) を out[0..3] に入れる。成功 0、駄目なら -1。
 * 桁数は見ないので "192.168.001.050" のような 0 詰めも通る (8 進扱いはしない)。 */
static int
parse_ipv4 (const char *s, unsigned char *out)
{
  int i, v, digits;

  for (i = 0; i < 4; i++)
    {
      v = 0;
      digits = 0;
      for (; *s >= '0' && *s <= '9'; s++)
        {
          v = v * 10 + (*s - '0');
          if (v > 255)
            return -1;
          digits++;
        }
      if (digits == 0)
        return -1;
      /* オクテットの後ろは、途中なら '.'、最後なら文字列の終わり */
      if (*s != ((i < 3) ? '.' : '\0'))
        return -1;
      if (i < 3)
        s++;
      out[i] = v;
    }
  return 0;
}

/* 4 オクテットを "a.b.c.d" にして buf に書き、文字数を返す (NUL 終端。buf は 16 バイト以上) */
static int
fmt_ipv4 (char *buf, const unsigned char *ip)
{
  int i, len = 0;

  for (i = 0; i < 4; i++)
    {
      if (i)
        buf[len++] = '.';
      len += fmt_dec (buf + len, ip[i]);
    }
  return len;
}

static int
usage (void)
{
  put_str (2, "usage: rexd -a <IPv4> [port]   (default port 7008)\n"
              "  -a <IPv4>  the only peer address allowed to connect (required)\n");
  return 1;
}

/* "rexd: <msg> failed (<rc>)\n" を stderr へ */
static void
fail (const char *what, long rc)
{
  put_str (2, "rexd: ");
  put_str (2, what);
  put_str (2, " failed (");
  put_dec (2, rc);
  put_str (2, ")\n");
}

/* ---- HELP キー ---- */

/* IOCS _BITSNS: グループ 10 のビット 4 が HELP */
#define HELP_GROUP   0x0a
#define HELP_BIT     0x10

static int
help_down (void)
{
  return (_iocs_bitsns (HELP_GROUP) & HELP_BIT) != 0;
}

/* HELP が離れるまで待つ (xip のスレッドを止めないように譲りながら) */
static void
help_release (void)
{
  while (help_down ())
    _dos_change_pr ();
}

/* DOS _KFLUSH を、フラッシュだけで入力しないモード (-1) で呼ぶ。dos.h に無いので自前 */
static void
dos_kflush (void)
{
  register int d0 __asm__ ("d0");

  __asm__ volatile ("move.w #-1,-(%%sp)\n\t"
                    ".short 0xff0c\n\t"
                    "addq.l #2,%%sp"
                    : "=d" (d0) : : "memory", "cc");
  (void) d0;
}

/* IOCS _B_KEYINP (0) / _B_KEYSNS (1)。d3 を壊すことがあるのに、付属の関数は守らないので自前で呼ぶ */
static int
b_key (int func)
{
  register int d0 __asm__ ("d0") = func;

  __asm__ __volatile__ ("trap #15" : "+d" (d0) : : "d3", "cc", "memory");
  return d0;
}

/* たまっているキーを捨てる。画面に書いたときに CON が先読みして取り置いた分 (DOS) と、キーバッファの分 (IOCS) */
static void
key_discard (void)
{
  dos_kflush ();
  while (b_key (1) != 0)
    b_key (0);
}

/* ---- ソケットへの送信 ---- */

/* len バイトを送り切る。送り切れなければ -1 */
static int
send_buf (int cs, const char *s, int len)
{
  int i, r;

  for (i = 0; i < len; i += r)
    {
      r = send (cs, s + i, len - i, 0);
      if (r <= 0)
        break;
    }
  if (i < len)
    {
      put_str (1, "rexd: short write (");
      put_dec (1, i);
      put_str (1, "/");
      put_dec (1, len);
      put_str (1, ")\n");
      return -1;
    }
  return 0;
}

static int
send_str (int cs, const char *s)
{
  return send_buf (cs, s, strlen (s));
}

/* ---- コマンド ---- */

/* cd の引数 (トリム済み) を処理する。成功 0、失敗 -1 */
static int
change_dir (const char *path)
{
  int drive = -1;
  char c = path[0];

  if (c != '\0' && path[1] == ':')
    {
      if (c >= 'a' && c <= 'z')
        c -= 'a' - 'A';
      if (c < 'A' || c > 'Z')
        return -1;
      drive = c - 'A';
    }

  /* パス部分があれば chdir。ドライブ付きのまま渡す (そのドライブのカレントが変わる) */
  if (drive < 0 || path[2] != '\0')
    {
      if (chdir (path) < 0)
        return -1;
    }

  /* chdir がカレントドライブまで変えてくれるかは不明なので、自前で切り替える。
   * _CHGDRV の戻り値はドライブ数なので、切り替わったかは _CURDRV で確かめる。 */
  if (drive >= 0)
    {
      _dos_chgdrv (drive);
      if (_dos_curdrv () != drive)
        return -1;
    }
  return 0;
}

/* cd コマンドなら引数の先頭 (無ければ "") を返す。cd でなければ NULL。
 * COMMAND.X と同じく "cd.." "cd\" のように空白無しで続く形も受ける。 */
static char *
match_cd (char *line)
{
  char *p;

  if (strncasecmp (line, "cd", 2) != 0)
    return NULL;
  p = line + 2;
  if (*p != '\0' && *p != ' ' && *p != '\t' && *p != '.' && *p != '\\' && *p != '/')
    return NULL;
  while (*p == ' ' || *p == '\t')
    p++;
  return p;
}

static int
do_cd (int cs, const char *arg)
{
  char cwd[BUFSZ];

  if (*arg == '\0')
    {
      /* 引数無しは現在のディレクトリを返す */
      if (getcwd (cwd, sizeof (cwd)) == NULL)
        return send_str (cs, "rexd: getcwd failed\r\n");
      if (send_str (cs, cwd) < 0)
        return -1;
      return send_str (cs, "\r\n");
    }

  if (change_dir (arg) < 0)
    {
      put_str (1, "rexd: cd failed\n");
      return send_str (cs, "rexd: cd failed\r\n");
    }
  return send_str (cs, "ok\r\n");
}

/* bgdrv (裏でプログラムを動かす常駐プログラム) が居れば 1。
 * trap #1 の飛び先の 8 バイト手前に "BGDR" の印がある。
 * rexd から bgdrv を常駐させることもできるので、起動時に 1 度ではなく毎回調べる */
static int
bgdrv_resident (void)
{
  unsigned long to;

  to = (unsigned long) _iocs_b_lpeek ((const void *) 0x84) & 0x00fffffe;
  return _iocs_b_lpeek ((const void *) (to - 8)) == 0x42474452;    /* "BGDR" */
}

/* Human68k の「DOS コール処理中」の深さ (word)。0 以外の間はスレッドを切り替えない。
 * HUMAN.SYS 3.02 で確かめた番地。bgdrv が居るときだけ触る */
#define HU_INDOS (*(volatile unsigned short *) 0x1c08)

/* _DUP0 で付け替えた標準ハンドル 1 / 2 を戻す。s1 / s2 は付け替えたときの _DUP0 の
 * 戻り値で、負なら戻さない。
 *
 * bgdrv が居るときは 2 巡する。_DUP0 の第 1 引数は Human には「内部番号」だが、bgdrv 2.00 は
 * 「ハンドル」と見なし、今それが指す先を覚えて、スレッドが切り替わるたびに書き戻す。
 * _dos_dup0 (1, 1) で戻すと、1 巡目はまだ付け替え先を指しているハンドル 1 を見て、これから
 * 閉じるファイルを覚えてしまう。2 巡目なら Human 側が戻っているので正しい方を覚える。
 * 間で切り替わると間違った方を書き戻されるので、HU_INDOS を立てて切り替えを止める
 * (割り込みは止めない。止めると通信の受信を落とす)。 */
static void
std_restore (int s1, int s2)
{
  int bg = bgdrv_resident ();
  int ssp = 0;
  int pass;

  if (bg)
    {
      ssp = _dos_super (0);
      HU_INDOS += 1;
    }
  for (pass = 0; pass < (bg ? 2 : 1); pass++)
    {
      if (s2 >= 0)
        _dos_dup0 (s2, 2);
      if (s1 >= 0)
        _dos_dup0 (s1, 1);
    }
  if (bg)
    {
      HU_INDOS -= 1;
      _dos_super (ssp);
    }
}

/* COMMAND.X に渡して実行し、TMPFILE に落とした標準出力・標準エラー出力を送り返す */
static int
do_system (int cs, const char *cmd)
{
  /* "/C " + cmd */
  char cmdline[LINE_LIMIT + 8];
  char buf[BUFSZ];
  char num[12];
  long sent = 0;
  int rc, fd, n;
  int err = 0;
  int s1, s2, ok;

  strcpy (cmdline, "/C ");
  strcat (cmdline, cmd);

  /* 前回の残りを誤って送らないように先に消しておく (無ければ失敗するだけ) */
  unlink (TMPFILE);

  /* rexd 自身のハンドル 1 / 2 を TMPFILE に向けてから子を起こす (子は標準ハンドルを引き継ぐ)。
   * DOS _DUP0 は複製ではなく「標準ハンドル n の指す先を fd に付け替える」だけなので、
   * 付け替えている間は fd を閉じてはいけない (閉じると 1 / 2 が閉じたハンドルを指す)。
   * 戻すときは _DUP0 が返した「付け替え前の指す先」を std_restore に渡す。
   * 差し替えている間は put_str (1, ...) を呼ばないこと (ファイルに混ざる)。 */
  s1 = s2 = -1;
  fd = open (TMPFILE, O_WRONLY | O_CREAT | O_TRUNC | O_BINARY, 0666);
  if (fd >= 0)
    {
      s1 = _dos_dup0 (fd, 1);
      if (s1 >= 0)
        s2 = _dos_dup0 (fd, 2);
    }
  ok = (fd >= 0 && s1 >= 0 && s2 >= 0);

  rc = ok ? system (cmdline) : 0;

  /* 成否に関わらず元に戻してから閉じる */
  std_restore (s1, s2);
  if (fd >= 0)
    close (fd);
  if (!ok)
    {
      unlink (TMPFILE);
      put_str (1, "rexd: redirect failed\n");
      return send_str (cs, "rexd: redirect failed\r\n");
    }

  if (rc == -1)
    {
      /* シェルが見つからない、コマンド行が長すぎる (E2BIG) 等 */
      unlink (TMPFILE);
      put_str (1, "rexd: system() failed\n");
      return send_str (cs, "rexd: system() failed\r\n");
    }

  /* 開けなければ出力無しとして扱う。改行は COMMAND.X が書いた CR LF のまま送る */
  fd = open (TMPFILE, O_RDONLY | O_BINARY);
  if (fd >= 0)
    {
      while ((n = read (fd, buf, sizeof (buf))) > 0)
        {
          if (send_buf (cs, buf, n) < 0)
            {
              err = -1;
              break;
            }
          sent += n;
        }
      close (fd);
      unlink (TMPFILE);
    }

  put_str (1, "rexd: exit ");
  put_dec (1, rc);
  put_str (1, ", ");
  put_dec (1, sent);
  put_str (1, " bytes sent\n");

  if (err < 0)
    return -1;

  fmt_dec (num, rc);
  if (send_str (cs, "[exit ") < 0 || send_str (cs, num) < 0)
    return -1;
  return send_str (cs, "]\r\n");
}

/* ---- ファイル転送 (put / get) ---- */

/* line が word そのもの、または word + 空白で始まるなら引数の先頭を返す。違えば NULL */
static char *
match_word (char *line, const char *word)
{
  int len = strlen (word);
  char *p;

  if (strncmp (line, word, len) != 0)
    return NULL;
  p = line + len;
  if (*p != '\0' && *p != ' ' && *p != '\t')
    return NULL;
  while (*p == ' ' || *p == '\t')
    p++;
  return p;
}

/* "rexd: <what> failed (<why>)" を画面と相手に出す。send の結果を返す */
static int
xfer_fail (int cs, const char *what, const char *why)
{
  put_str (1, "rexd: ");
  put_str (1, what);
  put_str (1, " failed (");
  put_str (1, why);
  put_str (1, ")\n");
  if (send_str (cs, "rexd: ") < 0 || send_str (cs, what) < 0
      || send_str (cs, " failed (") < 0 || send_str (cs, why) < 0)
    return -1;
  return send_str (cs, ")\r\n");
}

/* "ok <size> <crc>" を返し、画面に "rexd: <what> <path> <size> bytes ok" を出す */
static int
xfer_ok (int cs, const char *what, const char *path, long size, unsigned long crc)
{
  char num[12], hex[9];

  fmt_dec (num, size);
  fmt_hex8 (hex, crc);
  put_str (1, "rexd: ");
  put_str (1, what);
  put_str (1, " ");
  put_str (1, path);
  put_str (1, " ");
  put_str (1, num);
  put_str (1, " bytes ok, crc ");
  put_str (1, hex);
  put_str (1, "\n");
  if (send_str (cs, "ok ") < 0 || send_str (cs, num) < 0
      || send_str (cs, " ") < 0 || send_str (cs, hex) < 0)
    return -1;
  return send_str (cs, "\r\n");
}

/* put <path> <size>。pending は「この行の後ろに読み込み済みの未処理バイトがある」。
 * 戻り値: 0 続ける、-1 接続を切る */
static int
do_put (int cs, char *arg, int pending)
{
  struct pollfd pfd;
  char *path = arg, *sp, *end;
  long size, remain;
  unsigned long crc = 0xffffffffUL;
  const char *why = NULL;
  int fd, n, r, want;

  /* 最後の空白で path と size に分ける (path に空白は入らない前提) */
  sp = NULL;
  for (end = arg; *end; end++)
    if (*end == ' ' || *end == '\t')
      sp = end;
  if (sp == NULL)
    return xfer_fail (cs, "put", "usage: put <path> <size>");
  size = parse_size (sp + 1);
  while (sp > arg && (sp[-1] == ' ' || sp[-1] == '\t'))
    sp--;
  *sp = '\0';
  if (*path == '\0' || size < 0)
    return xfer_fail (cs, "put", "usage: put <path> <size>");

  /* ready を返す前にデータが来ている = 相手がプロトコルを守っていない */
  if (pending)
    {
      xfer_fail (cs, "put", "data arrived before ready");
      return -1;
    }

  fd = open (path, O_WRONLY | O_CREAT | O_TRUNC | O_BINARY, 0666);
  if (fd < 0)
    return xfer_fail (cs, "put", "cannot open");

  if (send_str (cs, "ready\r\n") < 0)
    {
      close (fd);
      unlink (path);
      return -1;
    }

  for (remain = size; remain > 0; remain -= n)
    {
      pfd.fd = cs;
      pfd.events = POLLIN;
      pfd.revents = 0;
      r = poll (&pfd, 1, XFER_TIMEOUT * 1000);
      if (r <= 0)
        {
          why = (r == 0) ? "timeout" : "poll";
          break;
        }
      want = (remain < XFER_BUFSZ) ? (int) remain : XFER_BUFSZ;
      n = read (cs, xbuf, want);       /* recv にしない (理由は serve に) */
      if (n <= 0)
        {
          why = "peer closed";
          break;
        }
      if (write (fd, xbuf, n) != n)
        {
          why = "write (disk full?)";
          break;
        }
      crc = crc_update (crc, xbuf, n);
    }

  if (close (fd) < 0 && why == NULL)
    why = "close";
  if (why != NULL)
    {
      unlink (path);
      xfer_fail (cs, "put", why);
      return -1;
    }
  return xfer_ok (cs, "put", path, size, ~crc);
}

/* get <path>。戻り値: 0 続ける、-1 接続を切る */
static int
do_get (int cs, char *path)
{
  char num[12];
  long size, remain;
  unsigned long crc = 0xffffffffUL;
  int fd, n, want;

  if (*path == '\0')
    return xfer_fail (cs, "get", "usage: get <path>");
  fd = open (path, O_RDONLY | O_BINARY);
  if (fd < 0)
    return xfer_fail (cs, "get", "cannot open");
  size = lseek (fd, 0, SEEK_END);
  if (size < 0 || lseek (fd, 0, SEEK_SET) != 0)
    {
      close (fd);
      return xfer_fail (cs, "get", "lseek");
    }

  fmt_dec (num, size);
  if (send_str (cs, "size ") < 0 || send_str (cs, num) < 0 || send_str (cs, "\r\n") < 0)
    {
      close (fd);
      return -1;
    }

  for (remain = size; remain > 0; remain -= n)
    {
      want = (remain < XFER_BUFSZ) ? (int) remain : XFER_BUFSZ;
      n = read (fd, xbuf, want);
      if (n <= 0)
        {
          /* size を約束した後なので、続きを送れない以上は切るしかない */
          close (fd);
          put_str (1, "rexd: get failed (read)\n");
          return -1;
        }
      if (send_buf (cs, xbuf, n) < 0)
        {
          close (fd);
          return -1;
        }
      crc = crc_update (crc, xbuf, n);
    }
  close (fd);
  return xfer_ok (cs, "get", path, size, ~crc);
}

/* 1 行分 (NUL 終端、CR/LF 無し) を処理する。line は書き換える。
 * pending は「この行の後ろに読み込み済みの未処理バイトがある」 */
static int
do_line (int cs, char *line, int pending)
{
  char *arg;
  int len, r;

  /* 前後の空白をトリム */
  while (*line == ' ' || *line == '\t')
    line++;
  len = strlen (line);
  while (len > 0 && (line[len - 1] == ' ' || line[len - 1] == '\t'))
    len--;
  line[len] = '\0';

  if (len > 0)
    {
      put_str (1, "rexd: cmd <");
      put_buf (1, line, len);
      put_str (1, ">\n");

      if (strcmp (line, "bye") == 0)
        {
          send_str (cs, "bye\r\n");
          return ACT_BYE;
        }
      if (strcmp (line, "shutdown") == 0)
        {
          send_str (cs, "rexd: shutting down\r\n");
          return ACT_SHUTDOWN;
        }

      if ((arg = match_word (line, "put")) != NULL)
        r = do_put (cs, arg, pending);
      else if ((arg = match_word (line, "get")) != NULL)
        r = do_get (cs, arg);
      else if ((arg = match_cd (line)) != NULL)
        r = do_cd (cs, arg);
      else
        r = do_system (cs, line);
      if (r < 0)
        return ACT_ERROR;
    }

  /* 空行はプロンプトを出し直すだけ */
  if (send_str (cs, PROMPT) < 0)
    return ACT_ERROR;
  return ACT_CONT;
}

/* 接続を rexd 側から切る。xip の shutdown how=2 は abort で、RST を出して
 * TIME_WAIT を通らずに消える。普通の close() で FIN を出して閉じに行くと、
 * その 0.5〜3 秒後に実機ごと固まる (実機で確認) ので、自分から切るときは必ずこれを使う。 */
static void
abort_conn (int cs)
{
  shutdown (cs, 2);
  close (cs);
}

/* 1 接続の相手をする。接続はここでは閉じず、どう閉じるべきかを返す */
#define SRV_PEER_CLOSED 0       /* 相手が先に閉じた。普通に close() してよい */
#define SRV_ABORT       1       /* rexd 側から切る。abort_conn() で */
#define SRV_SHUTDOWN    2       /* abort_conn() してから rexd を終了する */

static int
serve (int cs)
{
  struct pollfd pfd;
  char buf[BUFSZ];
  char line[LINE_LIMIT + 1];
  int llen = 0;                 /* line に貯まっているバイト数 */
  int skip = 0;                 /* 長すぎる行を LF まで捨てている最中 */
  int n, r, i, act;

  if (send_str (cs, PROMPT) < 0)
    return SRV_ABORT;

  for (;;)
    {
      pfd.fd = cs;
      pfd.events = POLLIN;
      pfd.revents = 0;
      r = poll (&pfd, 1, IDLE_LIMIT * 1000);
      if (r < 0)
        {
          fail ("poll()", r);
          return SRV_ABORT;
        }
      if (r == 0)
        {
          put_str (1, "rexd: idle for ");
          put_dec (1, IDLE_LIMIT);
          put_str (1, " seconds -- closing\n");
          return SRV_ABORT;
        }

      /* recv ではなく read で読む。xip の recv (31 番) は、届いたかたまりのうち頼んだ長さを超えた分を
       * 捨てるので、長い行では LF ごと消えて返事ができなくなる。read (29 番) は残りを取り置き、
       * 次の poll / read で渡してくれる。 */
      n = read (cs, buf, sizeof (buf));
      if (n == 0)
        {
          put_str (1, "rexd: peer closed\n");
          return SRV_PEER_CLOSED;
        }
      if (n < 0)
        {
          fail ("read()", n);
          return SRV_ABORT;
        }

      /* 行バッファに貯めて LF で切る。CR は捨てる */
      for (i = 0; i < n; i++)
        {
          char c = buf[i];

          if (c == '\r')
            continue;
          if (c != '\n')
            {
              if (skip)
                continue;
              if (llen >= LINE_LIMIT)
                {
                  skip = 1;
                  continue;
                }
              line[llen++] = c;
              continue;
            }

          if (skip)
            {
              /* 上限を超えた行は実行せず、LF まで来たところで捨てる */
              skip = 0;
              llen = 0;
              put_str (1, "rexd: line too long\n");
              if (send_str (cs, "rexd: line too long\r\n" PROMPT) < 0)
                act = ACT_ERROR;
              else
                act = ACT_CONT;
            }
          else
            {
              line[llen] = '\0';
              llen = 0;
              act = do_line (cs, line, i + 1 < n);
            }

          if (act == ACT_BYE)
            {
              put_str (1, "rexd: bye\n");
              return SRV_ABORT;
            }
          if (act == ACT_SHUTDOWN)
            {
              put_str (1, "rexd: shutdown requested\n");
              return SRV_SHUTDOWN;
            }
          if (act == ACT_ERROR)
            {
              put_str (1, "rexd: send failed -- closing\n");
              return SRV_ABORT;
            }
        }
    }
}

int
main (int argc, char **argv)
{
  struct sockaddr_in me, peer;
  unsigned char allow[4];       /* -a で指定された、接続を許す相手 */
  char addr[16], allowstr[16];
  int ls, cs, r, i, stop;
  int by_help;
  socklen_t plen;
  int port = DEFAULT_PORT;
  int have_allow = 0, have_port = 0;

  crc_init ();

  /* rexd -a <IPv4> [port]。-a と port の順はどちらでもよい。どちらも 1 回だけ */
  for (i = 1; i < argc; i++)
    {
      if (strcmp (argv[i], "-a") == 0)
        {
          if (have_allow || ++i >= argc || parse_ipv4 (argv[i], allow) < 0)
            return usage ();
          have_allow = 1;
        }
      else
        {
          if (have_port || (port = parse_port (argv[i])) < 0)
            return usage ();
          have_port = 1;
        }
    }
  if (!have_allow)
    return usage ();
  fmt_ipv4 (allowstr, allow);
  make_tmpname ();

  ls = socket (AF_INET, SOCK_STREAM, 0);
  if (ls < 0)
    {
      put_str (2, "rexd: socket() failed -- TCP/IP stack not resident? run xip.x first\n");
      return 1;
    }

  memset (&me, 0, sizeof (me));
  me.sin_family = AF_INET;
  me.sin_port = htons (port);
  me.sin_addr.s_addr = htonl (INADDR_ANY);
  r = bind (ls, (struct sockaddr *) &me, sizeof (me));
  if (r < 0)
    {
      fail ("bind()", r);
      close (ls);
      return 1;
    }
  r = listen (ls, 1);
  if (r < 0)
    {
      fail ("listen()", r);
      close (ls);
      return 1;
    }

  put_str (1, "rexd: listening on port ");
  put_dec (1, port);
  put_str (1, " (socket ");
  put_dec (1, ls);
  put_str (1, "), peer ");
  put_str (1, allowstr);
  put_str (1, " only\n");
  put_str (1, "rexd: temp file ");
  put_str (1, tmppath);
  put_str (1, "\n");

  for (;;)
    {
      /* accept() はブロックする。xip.x の文書によれば HELP キーで強制タイムアウトできる。
       * その場合は accept() が失敗して返るので、それを rexd の終了として扱う。 */
      put_str (1, "rexd: waiting in accept() -- press HELP to force a timeout\n");

      memset (&peer, 0, sizeof (peer));
      plen = sizeof (peer);
      cs = accept (ls, (struct sockaddr *) &peer, &plen);
      if (cs < 0)
        {
          /* xip は HELP が押されている間だけ時間切れを早める。だから、ここで押されていれば
           * HELP で返ったと分かる。画面に出すと遅れるので、その前に見る */
          by_help = help_down ();
          fail ("accept()", cs);
          close (ls);
          if (by_help)
            {
              help_release ();
              key_discard ();   /* 残すと、COMMAND.X が HELP 画面を出す */
            }
          return 1;
        }

      /* ピアのアドレス (ネットワークバイトオーダーの 4 バイト) を表示用に "a.b.c.d" にする */
      fmt_ipv4 (addr, (const unsigned char *) &peer.sin_addr.s_addr);

      put_str (1, "rexd: ACCEPTED socket ");
      put_dec (1, cs);
      put_str (1, " from ");
      put_str (1, addr);
      put_str (1, " port ");
      put_dec (1, ntohs (peer.sin_port));
      put_str (1, "\n");

      /* 照合は文字列ではなく 4 バイトの数値で行う */
      if (memcmp (&peer.sin_addr.s_addr, allow, 4) != 0)
        {
          put_str (1, "rexd: REJECTED ");
          put_str (1, addr);
          put_str (1, " (not ");
          put_str (1, allowstr);
          put_str (1, ")\n");
          abort_conn (cs);
          continue;
        }

      stop = serve (cs);
      if (stop == SRV_PEER_CLOSED)
        close (cs);
      else
        abort_conn (cs);
      if (stop == SRV_SHUTDOWN)
        break;
    }

  close (ls);
  put_str (1, "rexd: done\n");
  return 0;
}
