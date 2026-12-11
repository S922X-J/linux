// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean-room Dolby Vision control path, VSVDB/VSIF builder, and Amlogic
 * G12A/G12B Core 1A / Core 2A / Core 3 register synthesizer for drm/meson.
 */

#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/string.h>

#include "meson_dovi.h"

#define DOVI_D65_WX_Q26		0x0140346e
#define DOVI_D65_WY_Q26		0x0150e560
#define DOVI_BT2020_RX_Q26	0x02d4fdf4
#define DOVI_BT2020_RY_Q26	0x012b020c
#define DOVI_BT2020_GX_Q26	0x00ae147b
#define DOVI_BT2020_GY_Q26	0x033020c5
#define DOVI_BT2020_BX_Q26	0x008624dd
#define DOVI_BT2020_BY_Q26	0x002f1a9f

/*
 * Clean-room 1025-point SMPTE ST 2084 EOTF anchor table in Q18 (10000 * 2^18).
 * Entry k corresponds to PQ = (k * 4) / 4096 for k=0..1023, and 1.0 for k=1024.
 */
static const u32 st2084_q18_anchors[1025] = {
	0u, 11u, 34u, 69u, 113u,
	167u, 230u, 303u, 386u, 478u,
	580u, 691u, 813u, 945u, 1088u,
	1240u, 1404u, 1578u, 1764u, 1961u,
	2169u, 2389u, 2621u, 2865u, 3121u,
	3390u, 3672u, 3967u, 4275u, 4596u,
	4931u, 5281u, 5644u, 6022u, 6414u,
	6822u, 7244u, 7682u, 8136u, 8606u,
	9092u, 9595u, 10114u, 10650u, 11204u,
	11775u, 12365u, 12972u, 13598u, 14243u,
	14907u, 15590u, 16293u, 17016u, 17759u,
	18523u, 19307u, 20113u, 20941u, 21790u,
	22662u, 23556u, 24473u, 25413u, 26377u,
	27365u, 28377u, 29413u, 30475u, 31562u,
	32674u, 33813u, 34978u, 36170u, 37389u,
	38635u, 39910u, 41212u, 42544u, 43905u,
	45295u, 46715u, 48165u, 49647u, 51159u,
	52703u, 54279u, 55887u, 57528u, 59203u,
	60911u, 62654u, 64431u, 66244u, 68091u,
	69975u, 71896u, 73853u, 75848u, 77881u,
	79952u, 82062u, 84212u, 86401u, 88631u,
	90902u, 93215u, 95569u, 97966u, 100405u,
	102889u, 105416u, 107989u, 110606u, 113269u,
	115979u, 118735u, 121539u, 124391u, 127291u,
	130241u, 133241u, 136291u, 139392u, 142545u,
	145750u, 149008u, 152319u, 155685u, 159105u,
	162581u, 166113u, 169702u, 173348u, 177052u,
	180815u, 184638u, 188521u, 192464u, 196470u,
	200537u, 204668u, 208862u, 213121u, 217445u,
	221835u, 226291u, 230815u, 235408u, 240069u,
	244800u, 249602u, 254476u, 259421u, 264439u,
	269532u, 274699u, 279941u, 285260u, 290656u,
	296130u, 301682u, 307315u, 313028u, 318823u,
	324701u, 330661u, 336706u, 342837u, 349053u,
	355356u, 361748u, 368228u, 374799u, 381460u,
	388213u, 395060u, 402000u, 409035u, 416166u,
	423394u, 430720u, 438145u, 445670u, 453296u,
	461025u, 468857u, 476794u, 484836u, 492985u,
	501241u, 509607u, 518083u, 526670u, 535369u,
	544182u, 553110u, 562154u, 571315u, 580595u,
	589994u, 599514u, 609157u, 618923u, 628814u,
	638830u, 648974u, 659247u, 669650u, 680184u,
	690851u, 701652u, 712588u, 723661u, 734873u,
	746224u, 757716u, 769350u, 781129u, 793053u,
	805123u, 817343u, 829712u, 842232u, 854906u,
	867734u, 880718u, 893859u, 907160u, 920622u,
	934246u, 948034u, 961988u, 976109u, 990399u,
	1004860u, 1019494u, 1034301u, 1049285u, 1064446u,
	1079786u, 1095308u, 1111013u, 1126902u, 1142978u,
	1159243u, 1175698u, 1192345u, 1209186u, 1226223u,
	1243458u, 1260893u, 1278530u, 1296371u, 1314418u,
	1332672u, 1351136u, 1369813u, 1388703u, 1407809u,
	1427134u, 1446679u, 1466446u, 1486438u, 1506657u,
	1527105u, 1547784u, 1568696u, 1589844u, 1611230u,
	1632857u, 1654726u, 1676840u, 1699202u, 1721813u,
	1744676u, 1767794u, 1791169u, 1814803u, 1838699u,
	1862860u, 1887287u, 1911984u, 1936954u, 1962198u,
	1987719u, 2013520u, 2039604u, 2065973u, 2092630u,
	2119578u, 2146819u, 2174357u, 2202194u, 2230333u,
	2258777u, 2287528u, 2316590u, 2345966u, 2375658u,
	2405669u, 2436003u, 2466663u, 2497651u, 2528971u,
	2560626u, 2592619u, 2624953u, 2657631u, 2690657u,
	2724034u, 2757764u, 2791853u, 2826302u, 2861115u,
	2896296u, 2931847u, 2967773u, 3004078u, 3040763u,
	3077834u, 3115293u, 3153144u, 3191391u, 3230038u,
	3269088u, 3308545u, 3348412u, 3388695u, 3429395u,
	3470518u, 3512067u, 3554046u, 3596460u, 3639311u,
	3682605u, 3726344u, 3770534u, 3815179u, 3860282u,
	3905848u, 3951881u, 3998386u, 4045367u, 4092827u,
	4140772u, 4189206u, 4238134u, 4287560u, 4337488u,
	4387923u, 4438870u, 4490334u, 4542319u, 4594830u,
	4647872u, 4701449u, 4755567u, 4810230u, 4865444u,
	4921213u, 4977542u, 5034438u, 5091903u, 5149945u,
	5208568u, 5267778u, 5327579u, 5387978u, 5448979u,
	5510588u, 5572810u, 5635652u, 5699118u, 5763215u,
	5827948u, 5893323u, 5959345u, 6026021u, 6093357u,
	6161357u, 6230029u, 6299379u, 6369412u, 6440135u,
	6511553u, 6583674u, 6656504u, 6730048u, 6804314u,
	6879307u, 6955035u, 7031504u, 7108721u, 7186691u,
	7265424u, 7344924u, 7425198u, 7506255u, 7588101u,
	7670742u, 7754187u, 7838442u, 7923514u, 8009411u,
	8096140u, 8183709u, 8272126u, 8361397u, 8451530u,
	8542533u, 8634415u, 8727182u, 8820842u, 8915404u,
	9010876u, 9107266u, 9204581u, 9302831u, 9402023u,
	9502167u, 9603269u, 9705340u, 9808387u, 9912419u,
	10017446u, 10123475u, 10230516u, 10338578u, 10447670u,
	10557801u, 10668980u, 10781216u, 10894520u, 11008899u,
	11124365u, 11240927u, 11358594u, 11477376u, 11597283u,
	11718325u, 11840512u, 11963854u, 12088362u, 12214045u,
	12340915u, 12468981u, 12598254u, 12728746u, 12860466u,
	12993426u, 13127636u, 13263108u, 13399853u, 13537882u,
	13677206u, 13817837u, 13959786u, 14103066u, 14247687u,
	14393661u, 14541002u, 14689719u, 14839827u, 14991336u,
	15144260u, 15298611u, 15454401u, 15611643u, 15770350u,
	15930535u, 16092211u, 16255391u, 16420088u, 16586315u,
	16754087u, 16923416u, 17094317u, 17266803u, 17440888u,
	17616586u, 17793911u, 17972879u, 18153502u, 18335797u,
	18519776u, 18705456u, 18892851u, 19081977u, 19272848u,
	19465480u, 19659888u, 19856088u, 20054095u, 20253926u,
	20455597u, 20659123u, 20864522u, 21071808u, 21281000u,
	21492114u, 21705166u, 21920173u, 22137154u, 22356124u,
	22577102u, 22800106u, 23025152u, 23252259u, 23481445u,
	23712728u, 23946126u, 24181659u, 24419345u, 24659202u,
	24901250u, 25145508u, 25391995u, 25640731u, 25891735u,
	26145028u, 26400630u, 26658560u, 26918839u, 27181488u,
	27446528u, 27713979u, 27983862u, 28256200u, 28531013u,
	28808322u, 29088151u, 29370521u, 29655454u, 29942972u,
	30233099u, 30525857u, 30821269u, 31119359u, 31420150u,
	31723665u, 32029929u, 32338965u, 32650798u, 32965452u,
	33282953u, 33603324u, 33926591u, 34252779u, 34581915u,
	34914023u, 35249130u, 35587262u, 35928446u, 36272708u,
	36620075u, 36970574u, 37324234u, 37681081u, 38041143u,
	38404449u, 38771027u, 39140905u, 39514113u, 39890680u,
	40270635u, 40654008u, 41040828u, 41431126u, 41824933u,
	42222279u, 42623194u, 43027712u, 43435862u, 43847676u,
	44263188u, 44682429u, 45105432u, 45532229u, 45962855u,
	46397342u, 46835725u, 47278038u, 47724314u, 48174589u,
	48628899u, 49087277u, 49549760u, 50016384u, 50487185u,
	50962200u, 51441466u, 51925020u, 52412899u, 52905142u,
	53401786u, 53902871u, 54408435u, 54918518u, 55433159u,
	55952398u, 56476276u, 57004834u, 57538111u, 58076151u,
	58618994u, 59166683u, 59719260u, 60276768u, 60839251u,
	61406752u, 61979315u, 62556985u, 63139806u, 63727824u,
	64321085u, 64919635u, 65523519u, 66132785u, 66747481u,
	67367653u, 67993350u, 68624621u, 69261515u, 69904081u,
	70552369u, 71206429u, 71866312u, 72532070u, 73203753u,
	73881415u, 74565108u, 75254884u, 75950798u, 76652904u,
	77361255u, 78075907u, 78796916u, 79524338u, 80258229u,
	80998645u, 81745645u, 82499287u, 83259629u, 84026730u,
	84800651u, 85581450u, 86369188u, 87163928u, 87965730u,
	88774658u, 89590773u, 90414139u, 91244821u, 92082883u,
	92928391u, 93781409u, 94642004u, 95510244u, 96386195u,
	97269927u, 98161508u, 99061006u, 99968493u, 100884039u,
	101807715u, 102739593u, 103679746u, 104628247u, 105585170u,
	106550590u, 107524581u, 108507220u, 109498584u, 110498749u,
	111507794u, 112525797u, 113552838u, 114588998u, 115634356u,
	116688994u, 117752996u, 118826444u, 119909421u, 121002013u,
	122104305u, 123216384u, 124338335u, 125470247u, 126612208u,
	127764308u, 128926637u, 130099286u, 131282347u, 132475911u,
	133680074u, 134894929u, 136120572u, 137357097u, 138604604u,
	139863189u, 141132950u, 142413989u, 143706405u, 145010299u,
	146325775u, 147652935u, 148991884u, 150342727u, 151705570u,
	153080521u, 154467688u, 155867179u, 157279105u, 158703577u,
	160140708u, 161590610u, 163053399u, 164529188u, 166018095u,
	167520237u, 169035733u, 170564701u, 172107264u, 173663543u,
	175233660u, 176817740u, 178415909u, 180028292u, 181655017u,
	183296213u, 184952010u, 186622539u, 188307932u, 190008324u,
	191723848u, 193454641u, 195200841u, 196962585u, 198740014u,
	200533269u, 202342493u, 204167829u, 206009423u, 207867421u,
	209741970u, 211633221u, 213541324u, 215466431u, 217408695u,
	219368272u, 221345317u, 223339989u, 225352446u, 227382851u,
	229431364u, 231498149u, 233583373u, 235687202u, 237809804u,
	239951349u, 242112009u, 244291957u, 246491369u, 248710419u,
	250949288u, 253208153u, 255487198u, 257786605u, 260106558u,
	262447246u, 264808855u, 267191577u, 269595603u, 272021127u,
	274468344u, 276937453u, 279428653u, 281942144u, 284478129u,
	287036815u, 289618408u, 292223116u, 294851150u, 297502725u,
	300178053u, 302877354u, 305600844u, 308348746u, 311121283u,
	313918679u, 316741163u, 319588964u, 322462314u, 325361446u,
	328286597u, 331238006u, 334215913u, 337220562u, 340252196u,
	343311065u, 346397418u, 349511508u, 352653590u, 355823920u,
	359022759u, 362250368u, 365507014u, 368792961u, 372108482u,
	375453848u, 378829333u, 382235217u, 385671778u, 389139301u,
	392638070u, 396168374u, 399730506u, 403324757u, 406951427u,
	410610813u, 414303220u, 418028952u, 421788318u, 425581630u,
	429409201u, 433271350u, 437168398u, 441100667u, 445068484u,
	449072181u, 453112089u, 457188546u, 461301890u, 465452465u,
	469640618u, 473866698u, 478131057u, 482434053u, 486776046u,
	491157399u, 495578478u, 500039655u, 504541304u, 509083802u,
	513667532u, 518292878u, 522960229u, 527669978u, 532422523u,
	537218263u, 542057602u, 546940950u, 551868719u, 556841325u,
	561859189u, 566922735u, 572032393u, 577188595u, 582391778u,
	587642385u, 592940861u, 598287657u, 603683227u, 609128031u,
	614622533u, 620167200u, 625762507u, 631408930u, 637106952u,
	642857060u, 648659747u, 654515508u, 660424847u, 666388269u,
	672406286u, 678479416u, 684608180u, 690793105u, 697034724u,
	703333575u, 709690201u, 716105150u, 722578976u, 729112238u,
	735705502u, 742359339u, 749074324u, 755851039u, 762690074u,
	769592021u, 776557481u, 783587059u, 790681367u, 797841023u,
	805066651u, 812358882u, 819718352u, 827145705u, 834641591u,
	842206665u, 849841590u, 857547036u, 865323679u, 873172202u,
	881093295u, 889087655u, 897155986u, 905298999u, 913517412u,
	921811950u, 930183347u, 938632343u, 947159686u, 955766130u,
	964452440u, 973219385u, 982067745u, 990998306u, 1000011862u,
	1009109217u, 1018291181u, 1027558573u, 1036912220u, 1046352960u,
	1055881635u, 1065499099u, 1075206214u, 1085003850u, 1094892887u,
	1104874213u, 1114948727u, 1125117335u, 1135380952u, 1145740506u,
	1156196930u, 1166751169u, 1177404178u, 1188156922u, 1199010373u,
	1209965517u, 1221023348u, 1232184870u, 1243451099u, 1254823060u,
	1266301788u, 1277888332u, 1289583748u, 1301389106u, 1313305484u,
	1325333974u, 1337475679u, 1349731711u, 1362103196u, 1374591271u,
	1387197085u, 1399921799u, 1412766585u, 1425732629u, 1438821128u,
	1452033292u, 1465370344u, 1478833519u, 1492424065u, 1506143244u,
	1519992331u, 1533972614u, 1548085393u, 1562331985u, 1576713717u,
	1591231934u, 1605887993u, 1620683264u, 1635619133u, 1650697001u,
	1665918283u, 1681284410u, 1696796826u, 1712456992u, 1728266384u,
	1744226494u, 1760338828u, 1776604911u, 1793026282u, 1809604496u,
	1826341126u, 1843237762u, 1860296009u, 1877517490u, 1894903845u,
	1912456733u, 1930177829u, 1948068827u, 1966131437u, 1984367390u,
	2002778434u, 2021366336u, 2040132882u, 2059079876u, 2078209144u,
	2097522529u, 2117021895u, 2136709126u, 2156586127u, 2176654820u,
	2196917152u, 2217375090u, 2238030620u, 2258885751u, 2279942514u,
	2301202962u, 2322669170u, 2344343233u, 2366227274u, 2388323433u,
	2410633878u, 2433160798u, 2455906407u, 2478872942u, 2502062664u,
	2525477861u, 2549120844u, 2572993949u, 2597099538u, 2621440000u,
};

static const u32 bt1886_q18_anchors[33] = {
	1311u, 16945u, 56837u, 126587u, 230512u, 372228u,
	554888u, 781320u, 1054097u, 1375596u, 1748028u, 2173471u,
	2653888u, 3191139u, 3787000u, 4443167u, 5161269u, 5942872u,
	6789487u, 7702574u, 8683546u, 9733773u, 10854586u, 12047278u,
	13313111u, 14653312u, 16069079u, 17561585u, 19131972u, 20781362u,
	22510851u, 24321512u, 26214400u,
};

static const u32 hlg_1000_q18_anchors[33] = {
	0u, 17125u, 90387u, 239180u, 477066u, 815009u,
	1262401u, 1827552u, 2517969u, 3340539u, 4301644u, 5407256u,
	6662995u, 8074182u, 9645878u, 11382915u, 13289922u, 15496920u,
	18195118u, 21497451u, 25543196u, 30504126u, 36592085u, 44068342u,
	53255116u, 64549793u, 78442460u, 95537529u, 116580401u, 142490359u,
	174401126u, 213710893u, 262144000u,
};

/* Internal VPP interchange: LMS -> ICtCp_DM (Q12) and ICtCp_DM -> LMS (Q14) */
static const s16 k_lms_to_ictcp_dm_q12[9] = {
	 2048,   2048,     0,
	 3305,  -6806,  3501,
	17933, -17390,  -543,
};

static const s16 k_ictcp_dm_to_lms_q14[9] = {
	16384,   282,   1819,
	16384,  -282,  -1819,
	16384, 18351,  -5253,
};

/* Core 3 TV-LED tunnel output only: LMS -> IPTPQc2 (Q12) */
static const s16 k_lms_to_ipt_q12[9] = {
	1638,   1638,   819,
	18248, -19870,  1622,
	3300,   1463,  -4763,
};

static const s16 k_lms_inv_ct_ratio_q14[9] = {
	15686,   349,   349,
	  349, 15686,   349,
	  349,   349, 15686,
};

static const s16 k_lms_ct_ratio_q14[9] = {
	17128,  -373,  -373,
	 -373, 17129,  -373,
	 -373,  -373, 17129,
};

/* LMS_ct(0.04) -> target RGB (Q12, DE_CT2LEFT_rounded(1311)) */
static const s16 k_lms_ct_to_bt2020_rgb_q12[9] = {
	14078, -10268,   286,
	-3240,   8125,  -788,
	 -105,   -406,  4607,
};

static const s16 k_lms_ct_to_bt709_rgb_q12[9] = {
	25289, -21796,   603,
	-5424,  10487,  -967,
	  -47,  -1085,  5229,
};

static const s16 k_bt2020_rgb_to_ycc_q15[9] = {
	  7365,  19009,   1662,
	 -4005, -10336,  14339,
	 14339, -13187,  -1154,
};

static const s16 k_bt709_rgb_to_ycc_q15[9] = {
	  5961,  20051,   2023,
	 -3288, -11054,  14339,
	 14339, -13026,  -1316,
};

static const s16 k_identity_q0[9] = {
	1, 0, 0,
	0, 1, 0,
	0, 0, 1,
};

static const s16 k_out_dm_ipt_to_lms_q13[9] = {
	8194,   799,  1681,
	8194,  -933,  1091,
	8194,   267, -5545,
};

static const s16 k_out_dm_ct02_q14[9] = {
	17080,  -348,  -348,
	 -348, 17080,  -348,
	 -348,  -348, 17080,
};

/* Rec.709 RGB -> LMS * CT(0.04) (Q15, HPE D65) for Core 2A SDR OSD */
static const s16 k_bt709_rgb_to_lms_ct_q15[9] = {
	 9691,  20416,   2660,
	 5118,  23830,   3819,
	 1150,   5131,  26485,
};

u32 meson_dovi_pq12_to_l(u16 pq12)
{
	u32 idx, frac, a, b, span;

	if (pq12 >= 4095u)
		return st2084_q18_anchors[1024];

	idx = pq12 >> 2;
	frac = pq12 & 3u;
	a = st2084_q18_anchors[idx];
	b = st2084_q18_anchors[idx + 1u];
	span = (idx == 1023u) ? 3u : 4u;
	return a + (u32)div_u64((u64)(b - a) * frac, span);
}

u16 meson_dovi_l_to_pq12(u32 lum_q18)
{
	u32 lo = 0, hi = 1024, a, b, span, frac, pq;

	if (lum_q18 == 0)
		return 0;
	if (lum_q18 >= st2084_q18_anchors[1024])
		return 4095u;

	while (lo + 1u < hi) {
		u32 mid = (lo + hi) >> 1;

		if (st2084_q18_anchors[mid] <= lum_q18)
			lo = mid;
		else
			hi = mid;
	}

	a = st2084_q18_anchors[lo];
	b = st2084_q18_anchors[lo + 1u];
	span = (lo == 1023u) ? 3u : 4u;
	frac = (b > a) ? (u32)div_u64((u64)(lum_q18 - a) * span + (b - a) / 2u,
				      b - a) : 0;
	pq = (lo << 2) + frac;
	return pq > 4095u ? 4095u : (u16)pq;
}

static s32 dovi_sdiv(s64 num, s32 den)
{
	s64 q;

	if (den == 0)
		return S32_MAX;
	q = div_s64(num, den);
	if (q > S32_MAX)
		return S32_MAX;
	if (q < S32_MIN)
		return S32_MIN;
	return (s32)q;
}

static u16 get_be16(const u8 *p)
{
	return ((u16)p[0] << 8) | p[1];
}

static void put_be16(u8 *p, u16 v)
{
	p[0] = (u8)(v >> 8);
	p[1] = (u8)(v & 0xffu);
}

static void put_be32(u8 *p, u32 v)
{
	p[0] = (u8)(v >> 24);
	p[1] = (u8)((v >> 16) & 0xffu);
	p[2] = (u8)((v >> 8) & 0xffu);
	p[3] = (u8)(v & 0xffu);
}

static void pack_m33_regs(const s16 m[9], u16 shift, u32 out[5])
{
	out[0] = ((u32)(u16)m[0]) | ((u32)(u16)m[1] << 16);
	out[1] = ((u32)(u16)m[2]) | ((u32)(u16)m[3] << 16);
	out[2] = ((u32)(u16)m[4]) | ((u32)(u16)m[5] << 16);
	out[3] = ((u32)(u16)m[6]) | ((u32)(u16)m[7] << 16);
	out[4] = ((u32)(u16)m[8]) | ((u32)shift << 16);
}

static void compute_yuv2rgb_offsets(const s16 m[9], u32 off_y, u32 off_uv,
				    u32 out[3])
{
	int r;

	for (r = 0; r < 3; r++) {
		s64 acc = (s64)m[3 * r + 0] * (s64)off_y +
			  (s64)(m[3 * r + 1] + m[3 * r + 2]) * (s64)off_uv;
		out[r] = (u32)((u64)acc >> 16);
	}
}

static void get_signal_range(u32 bit_depth, u32 range_type,
			     u16 *out_min, u16 *out_span)
{
	if (bit_depth < 8u)
		bit_depth = 8u;
	if (bit_depth > 16u)
		bit_depth = 16u;

	switch (range_type) {
	case MESON_DOVI_RANGE_SMPTE:
		*out_min = (u16)(16u << (bit_depth - 8u));
		*out_span = (u16)(219u << (bit_depth - 8u));
		break;
	case MESON_DOVI_RANGE_FULL:
		*out_min = 0;
		*out_span = (u16)((1u << bit_depth) - 1u);
		break;
	case MESON_DOVI_RANGE_SDI: {
		u32 mn = 1u << (bit_depth - 8u);
		u32 mx = (bit_depth >= 10u) ? (1019u << (bit_depth - 10u)) : 254u;

		*out_min = (u16)mn;
		*out_span = (u16)(mx - mn);
		break;
	}
	default: {
		u32 mn = 16u << (bit_depth - 8u);

		*out_min = (u16)mn;
		*out_span = (u16)(((1u << bit_depth) - 1u) - mn);
		break;
	}
	}
}

static void compute_cvm_bypass_norm(u32 bit_depth, bool is_full_range,
				    u32 off_out[3], u32 *scale_out)
{
	s32 denom;

	if (bit_depth == 0) {
		off_out[0] = 0;
		off_out[1] = 0;
		off_out[2] = 0;
		*scale_out = S32_MAX;
		return;
	}
	if (bit_depth > 16u)
		bit_depth = 16u;

	off_out[0] = is_full_range ? 0 :
		     (bit_depth >= 4u ? (1u << (bit_depth - 4u)) : 0);
	off_out[1] = 1u << (bit_depth - 1u);
	off_out[2] = 1u << (bit_depth - 1u);

	if (is_full_range) {
		denom = (s32)((1u << bit_depth) - 1u);
	} else {
		u32 b = max_t(u32, bit_depth, 8u);

		denom = (s32)(219u << (b - 8u));
	}
	*scale_out = (u32)dovi_sdiv((s64)0xffffffffu, denom);
}

static s64 asr64(s64 x, unsigned int sh)
{
	if (sh == 0)
		return x;
	if (x >= 0)
		return (s64)((u64)x >> sh);
	return -1LL - (s64)((u64)(-1LL - x) >> sh);
}

static s32 asr32(s32 x, unsigned int sh)
{
	if (sh == 0)
		return x;
	if (x >= 0)
		return (s32)((u32)x >> sh);
	return -1 - (s32)((u32)(-1 - x) >> sh);
}

static u16 adjust64_m33_scale_to_16(const s64 m64[9], u16 s_in,
				    bool rounded, s16 out[9])
{
	u64 mx = 0;
	unsigned int d = 0;
	s64 half;
	int i;

	for (i = 0; i < 9; i++) {
		u64 a = (m64[i] < 0) ? (u64)(-(m64[i] + 1LL)) + 1ULL :
				       (u64)m64[i];
		if (a > mx)
			mx = a;
	}
	while (d < 48u && (mx >> d) > 32767ULL)
		d++;

	half = (rounded && d > 0) ? (1LL << (d - 1u)) : 0LL;
	for (i = 0; i < 9; i++) {
		s64 v = m64[i];

		if (rounded && d > 0)
			v += (v > 0) ? half : -half;
		v = asr64(v, d);
		out[i] = (s16)clamp_t(s64, v, -32768LL, 32767LL);
	}
	return (s_in >= d) ? (u16)(s_in - d) : 0;
}

static u16 apply_ct04_left_m33(const s16 m[9], u16 s_in, s16 out[9])
{
	s64 m64[9];
	int r, c;

	for (c = 0; c < 3; c++) {
		s64 col_sum = (s64)m[c] + (s64)m[3 + c] + (s64)m[6 + c];

		for (r = 0; r < 3; r++)
			m64[3 * r + c] = (s64)m[3 * r + c] * 28835LL +
					 col_sum * 1311LL;
	}
	return adjust64_m33_scale_to_16(m64, (u16)(s_in + 15u), true, out);
}

static u16 de_ct2left_rounded(const s16 m[9], u16 s_in, s32 c, s16 out[9])
{
	s64 denom = 32768LL - 3LL * (s64)c;
	s64 half = (denom + 1LL) >> 1;
	s64 q64[9];
	int i, j;

	for (i = 0; i < 3; i++) {
		s64 rsum = (s64)m[3 * i] + (s64)m[3 * i + 1] +
			   (s64)m[3 * i + 2];

		for (j = 0; j < 3; j++) {
			s64 num = (s64)m[3 * i + j] * 32768LL - rsum * (s64)c;
			s64 n12 = num * 4096LL;
			s64 adj = (num > 0) ? half : -half;

			q64[3 * i + j] = (s64)(s32)div64_s64(n12 + adj, denom);
		}
	}
	return adjust64_m33_scale_to_16(q64, (u16)(s_in + 12u), true, out);
}

static bool build_vsvdb_lms_ct_to_rgb(const struct meson_dovi_vsvdb_info *vsvdb,
				      s16 out[9], u16 *out_shift)
{
	static const s64 hpe_q28[9] = {
		 0x06676031LL,  0x0b524d33LL, -0x014afacbLL,
		-0x039eeac2LL,  0x12a521f6LL,  0x00bb30bcLL,
		 0LL,           0LL,           0x0eb10ca5LL,
	};
	s32 rx = vsvdb->rx, ry = vsvdb->ry;
	s32 gx = vsvdb->gx, gy = vsvdb->gy;
	s32 bx = vsvdb->bx, by = vsvdb->by;
	s32 wx = vsvdb->wx, wy = vsvdb->wy;
	s64 dx_rb = (s64)rx - (s64)bx;
	s64 dy_rb = (s64)ry - (s64)by;
	s64 dx_gb = (s64)gx - (s64)bx;
	s64 dy_gb = (s64)gy - (s64)by;
	s64 det52 = dy_gb * dx_rb - dy_rb * dx_gb;
	s32 det26 = (s32)asr64(det52, 26u);
	s64 dx_wb, dy_wb, lr, lg, sr, sg, sb;
	s32 rz, gz, bz, rgb2xyz[9], tmp[9], hi = 0, lo = -1;
	s64 m64[9], cof[9], det, a, b, c, d, e, f, g, h, k;
	s16 rgb2lms[9], lms2rgb[9];
	u16 s_lms, s_inv;
	unsigned int sh, d_sh = 0;
	int i, j;

	if (det26 == 0 || wy == 0)
		return false;

	dx_wb = (s64)wx - (s64)bx;
	dy_wb = (s64)wy - (s64)by;
	lr = div64_s64(dy_gb * dx_wb - dx_gb * dy_wb, det26);
	lg = div64_s64(dx_rb * dy_wb - dy_rb * dx_wb, det26);
	sr = div64_s64(lr * (1LL << 26), wy);
	sg = div64_s64(lg * (1LL << 26), wy);
	sb = div64_s64((1LL << 52) - ((lr + lg) * (1LL << 26)), wy);

	rz = (1 << 26) - rx - ry;
	gz = (1 << 26) - gx - gy;
	bz = (1 << 26) - bx - by;

	rgb2xyz[0] = (s32)(((u64)(sr * (s64)rx)) >> 26);
	rgb2xyz[1] = (s32)(((u64)(sg * (s64)gx)) >> 26);
	rgb2xyz[2] = (s32)(((u64)(sb * (s64)bx)) >> 26);
	rgb2xyz[3] = (s32)(((u64)(sr * (s64)ry)) >> 26);
	rgb2xyz[4] = (s32)(((u64)(sg * (s64)gy)) >> 26);
	rgb2xyz[5] = (s32)(((u64)(sb * (s64)by)) >> 26);
	rgb2xyz[6] = (s32)(((u64)(sr * (s64)rz)) >> 26);
	rgb2xyz[7] = (s32)(((u64)(sg * (s64)gz)) >> 26);
	rgb2xyz[8] = (s32)(((u64)(sb * (s64)bz)) >> 26);

	for (i = 0; i < 3; i++) {
		for (j = 0; j < 3; j++) {
			s64 acc = hpe_q28[3 * i + 0] * (s64)rgb2xyz[0 + j] +
				  hpe_q28[3 * i + 1] * (s64)rgb2xyz[3 + j] +
				  hpe_q28[3 * i + 2] * (s64)rgb2xyz[6 + j];

			m64[3 * i + j] = asr64(acc, 23u);
		}
	}

	s_lms = adjust64_m33_scale_to_16(m64, 31u, false, rgb2lms);

	a = rgb2lms[0];
	b = rgb2lms[1];
	c = rgb2lms[2];
	d = rgb2lms[3];
	e = rgb2lms[4];
	f = rgb2lms[5];
	g = rgb2lms[6];
	h = rgb2lms[7];
	k = rgb2lms[8];
	cof[0] = e * k - f * h;
	cof[1] = -(b * k - c * h);
	cof[2] = b * f - c * e;
	cof[3] = -(d * k - f * g);
	cof[4] = a * k - c * g;
	cof[5] = -(a * f - c * d);
	cof[6] = d * h - e * g;
	cof[7] = -(a * h - b * g);
	cof[8] = a * e - b * d;
	det = a * cof[0] + b * cof[3] + c * cof[6];
	if (det == 0)
		return false;

	sh = min_t(unsigned int, 2u * s_lms + 3u, 34u);
	for (i = 0; i < 9; i++) {
		s64 num = (s64)((u64)cof[i] << sh);
		s64 q = div64_s64(num, det);
		u64 u = (((u64)q >> 2) + 1ULL) >> 1;
		s32 w = (s32)(u32)u;

		tmp[i] = w;
		if (w > hi)
			hi = w;
		if (w < lo)
			lo = w;
	}

	while (hi >= 32768 || lo < -32768) {
		hi = (s32)((u32)hi >> 1);
		lo = asr32(lo, 1u);
		d_sh++;
	}

	for (i = 0; i < 9; i++) {
		s32 v = d_sh ? asr32(asr32(tmp[i], d_sh - 1u) + 1, 1u) : tmp[i];

		lms2rgb[i] = (s16)clamp_t(s32, v, -32768, 32767);
	}
	s_inv = (s_lms >= d_sh) ? (u16)(s_lms - d_sh) : 0;
	*out_shift = de_ct2left_rounded(lms2rgb, s_inv, 1311, out);
	return true;
}

static void vsvdb_set_defaults(struct meson_dovi_vsvdb_info *out)
{
	out->rx = DOVI_BT2020_RX_Q26;
	out->ry = DOVI_BT2020_RY_Q26;
	out->gx = DOVI_BT2020_GX_Q26;
	out->gy = DOVI_BT2020_GY_Q26;
	out->bx = DOVI_BT2020_BX_Q26;
	out->by = DOVI_BT2020_BY_Q26;
	out->wx = DOVI_D65_WX_Q26;
	out->wy = DOVI_D65_WY_Q26;
}

static s32 q26_from_f(s64 num, s64 den)
{
	return (s32)div64_s64(num * (1LL << 26) + den / 2, den);
}

int meson_dovi_parse_vsvdb(const u8 *buf, size_t len,
			   struct meson_dovi_vsvdb_info *out)
{
	u8 blk_len, dm_raw;

	if (!out)
		return -EINVAL;

	memset(out, 0, sizeof(*out));
	vsvdb_set_defaults(out);
	out->t_min_pq = 0;
	out->t_max_pq = 3079u;

	if (!buf || len < 12)
		return -EINVAL;
	if ((buf[0] & 0xe0u) != 0xe0u)
		return -EINVAL;

	blk_len = (buf[0] & 0x1fu) + 1u;
	if (blk_len > len || blk_len < 12)
		return -EINVAL;
	if (buf[1] != 0x01u || buf[2] != 0x46u ||
	    buf[3] != 0xd0u || buf[4] != 0x00u)
		return -EINVAL;

	out->valid = true;
	out->length = blk_len;
	out->version = (buf[5] >> 5) & 0x07u;

	dm_raw = (buf[5] >> 2) & 0x07u;
	if (dm_raw == 0)
		out->dm_version = 2;
	else if (dm_raw == 1)
		out->dm_version = 3;
	else
		out->dm_version = 4;

	if (out->version == 2 && blk_len >= 12) {
		out->supports_2160p60 = true;
		out->supports_yuv422_12bit = (buf[5] & 0x01u) != 0;
		out->supports_backlight_ctrl = (buf[5] & 0x02u) != 0;
		out->supports_global_dimming = (buf[6] & 0x04u) != 0;
		out->v2_interface = buf[7] & 0x03u;
		out->supports_10b_12b_444 =
			((buf[8] & 0x01u) << 1) | (buf[9] & 0x01u);
		out->std_mode = (out->v2_interface == 2 || out->v2_interface == 3);
		out->low_latency = true;
		out->t_min_pq = (u16)(((buf[6] >> 3) & 0x1fu) * 20u);
		out->t_max_pq = (u16)(2055u + ((buf[7] >> 3) & 0x1fu) * 65u);

		out->rx = (s32)((((u32)(buf[10] >> 3) & 0x1fu) << 18) | 0x02800000u);
		out->ry = (s32)((((u32)(buf[11] >> 3) & 0x1fu) << 18) | 0x01000000u);
		out->gx = (s32)(((u32)(buf[8] >> 1) & 0x7fu) << 18);
		out->gy = (s32)((((u32)(buf[9] >> 1) & 0x7fu) << 18) | 0x02000000u);
		out->bx = (s32)((((u32)buf[10] & 0x07u) << 18) | 0x00800000u);
		out->by = (s32)((((u32)buf[11] & 0x07u) << 18) | 0x00200000u);
		out->wx = DOVI_D65_WX_Q26;
		out->wy = DOVI_D65_WY_Q26;
	} else if (out->version == 1 && blk_len >= 12) {
		u32 tmin_code = (buf[7] >> 1) & 0x7fu;
		u32 tmax_code = (buf[6] >> 1) & 0x7fu;
		u32 tmax_nits = min_t(u32, 100u + tmax_code * 50u, 10000u);
		u32 tmin_q18 = (u32)div_u64((u64)tmin_code * tmin_code * (1u << 18),
					    127u * 127u);

		out->supports_2160p60 = (buf[5] & 0x01u) != 0;
		out->supports_yuv422_12bit = (buf[5] & 0x01u) != 0;
		out->supports_global_dimming = (buf[6] & 0x01u) != 0;
		out->std_mode = true;
		out->low_latency = (blk_len == 12) ? ((buf[8] & 0x01u) != 0) : false;
		out->t_max_pq = meson_dovi_l_to_pq12(tmax_nits * (1u << 18));
		out->t_min_pq = meson_dovi_l_to_pq12(tmin_q18);

		if (blk_len >= 15) {
			out->rx = q26_from_f(buf[9], 256);
			out->ry = q26_from_f(buf[10], 256);
			out->gx = q26_from_f(buf[11], 256);
			out->gy = q26_from_f(buf[12], 256);
			out->bx = q26_from_f(buf[13], 256);
			out->by = q26_from_f(buf[14], 256);
		} else {
			u32 ry_bits = (((u32)buf[11] & 0x07u) << 2) |
				      (((u32)buf[10] & 0x01u) << 1) |
				      ((u32)buf[9] & 0x01u);

			out->rx = (s32)((((u32)(buf[11] >> 3) & 0x1fu) << 18) | 0x02800000u);
			out->ry = (s32)((ry_bits << 18) | 0x01000000u);
			out->gx = (s32)(((u32)(buf[9] >> 1) & 0x7fu) << 18);
			out->gy = (s32)((((u32)(buf[10] >> 1) & 0x7fu) << 18) | 0x02000000u);
			out->bx = (s32)(((((u32)buf[8] >> 5) & 0x07u) << 18) | 0x00800000u);
			out->by = (s32)(((((u32)buf[8] >> 2) & 0x07u) << 18) | 0x00200000u);
		}
		out->wx = DOVI_D65_WX_Q26;
		out->wy = DOVI_D65_WY_Q26;
	} else if (out->version == 0 && blk_len >= 22) {
		out->supports_2160p60 = (buf[5] & 0x01u) != 0;
		out->supports_yuv422_12bit = (buf[5] & 0x01u) != 0;
		out->supports_global_dimming = (buf[5] & 0x04u) != 0;
		out->std_mode = true;
		out->low_latency = false;
		out->t_min_pq = (u16)(((u32)buf[18] >> 4) | ((u32)buf[19] << 4));
		out->t_max_pq = (u16)(((u32)buf[18] & 0x0fu) | ((u32)buf[20] << 4));
		out->rx = (s32)((((u32)buf[6] >> 4) << 14) | ((u32)buf[7] << 18));
		out->ry = (s32)((((u32)buf[6] & 0x0fu) << 14) | ((u32)buf[8] << 18));
		out->gx = (s32)((((u32)buf[9] >> 4) << 14) | ((u32)buf[10] << 18));
		out->gy = (s32)((((u32)buf[9] & 0x0fu) << 14) | ((u32)buf[11] << 18));
		out->bx = (s32)((((u32)buf[12] >> 4) << 14) | ((u32)buf[13] << 18));
		out->by = (s32)((((u32)buf[12] & 0x0fu) << 14) | ((u32)buf[14] << 18));
		out->wx = (s32)((((u32)buf[15] >> 4) << 14) | ((u32)buf[16] << 18));
		out->wy = (s32)((((u32)buf[15] & 0x0fu) << 14) | ((u32)buf[17] << 18));
	} else {
		out->valid = false;
		return -EINVAL;
	}

	return 0;
}

int meson_dovi_build_vsif(const struct meson_dovi_vsvdb_info *vsvdb,
			  const struct meson_dovi_vsif_param *param,
			  u8 *out, size_t out_cap)
{
	bool use_dolby_vsif;
	size_t pkt_len, i;
	u32 sum = 0;

	if (!param || !out)
		return -EINVAL;

	use_dolby_vsif = param->lowlatency ||
			 (vsvdb && vsvdb->valid &&
			  (vsvdb->version == 2 ||
			   (vsvdb->version == 1 && vsvdb->length == 12 &&
			    vsvdb->low_latency)));
	pkt_len = use_dolby_vsif ? 31 : 28;
	if (out_cap < pkt_len)
		return -EOVERFLOW;

	memset(out, 0, pkt_len);
	out[0] = 0x81u;
	out[1] = 0x01u;

	if (use_dolby_vsif) {
		u8 pb4 = 0, pb5;

		out[2] = 0x1bu;
		out[4] = 0x46u;
		out[5] = 0xd0u;
		out[6] = 0x00u;

		/* PB4: [7:5]=src_dm_version, bit1=DV_signal, bit0=low_latency */
		pb4 = (u8)(((u32)param->src_dm_version & 0x7u) << 5);
		if (param->lowlatency)
			pb4 |= 0x01u;
		if (param->dolby_vision_signal)
			pb4 |= 0x02u;
		out[7] = pb4;

		pb5 = 0;
		if (param->backlight_ctrl_md_present) {
			pb5 |= 0x80u | (u8)((param->eff_tmax_pq >> 8) & 0x0fu);
			out[9] = (u8)(param->eff_tmax_pq & 0xffu);
		}
		if (param->auxi_md_present)
			pb5 |= 0x40u;
		if (param->l11_md_present)
			pb5 |= 0x20u;
		out[8] = pb5;

		if (param->auxi_md_present) {
			out[10] = param->auxi_runmode;
			out[11] = param->auxi_runversion;
			out[12] = param->auxi_debug0;
		}
		if (param->l11_md_present) {
			out[13] = param->content_type;
			out[14] = param->intended_white_point;
			out[15] = param->l11_byte2;
			out[16] = param->l11_byte3;
		}
	} else {
		out[2] = 0x18u;
		out[4] = 0x03u;
		out[5] = 0x0cu;
		out[6] = 0x00u;
	}

	for (i = 0; i < pkt_len; i++)
		sum += out[i];
	out[3] = (u8)(0u - (sum & 0xffu));

	return (int)pkt_len;
}

static u32 pack_fixed_30(s32 int_part, u32 frac_part, u32 denom)
{
	u64 val = (((u64)(s64)int_part) << denom) | (u64)frac_part;

	return (u32)(val & 0x3fffffffULL);
}

static u32 pack_fixed_24(s32 int_part, u32 frac_part, u32 denom)
{
	u64 val = (((u64)(s64)int_part) << denom) | (u64)frac_part;

	return (u32)(val & 0x00ffffffULL);
}

static void pack_fixed_40(s32 int_part, u32 frac_part, u32 denom, u32 out[2])
{
	u64 val = (((u64)(s64)int_part) << denom) | (u64)frac_part;

	out[0] = (u32)(val & 0xffffffffULL);
	out[1] = (u32)((val >> 32) & 0xffULL);
}

int meson_dovi_pack_comp_regs(const struct meson_dovi_comp_cfg *in_cfg,
			      struct meson_dovi_comp_cfg *cfg,
			      u32 width, u32 height,
			      struct meson_dovi_comp_reg *reg)
{
	u32 denom, y_order = 0, u_order = 0, v_order = 0;
	int c, i, pi, k;

	if (!in_cfg || !cfg || !reg)
		return -EINVAL;

	if (cfg != in_cfg)
		*cfg = *in_cfg;
	denom = cfg->coefficient_log2_denom;
	if (denom > 23u)
		return -ERANGE;

	/* Hardware composer holds at most 9 Y pivots and 5 U/V pivots */
	if (cfg->num_pivots[0] > 9u)
		cfg->num_pivots[0] = 9u;
	if (cfg->num_pivots[1] > 5u)
		cfg->num_pivots[1] = 5u;
	if (cfg->num_pivots[2] > 5u)
		cfg->num_pivots[2] = 5u;

	if (cfg->rpu_bl_bit_depth == 8u) {
		cfg->rpu_bl_bit_depth = 10u;
		for (c = 0; c < 3; c++) {
			u32 np = cfg->num_pivots[c];
			u32 p;

			if (np == 0 || np > 9u)
				return -ERANGE;
			for (p = 0; p < np; p++)
				cfg->pivot_value[c][p] <<= 2;
			cfg->pivot_value[c][np - 1u] += 3u;
		}
	}

	if (cfg->rpu_el_bit_depth == 8u) {
		u64 frac_mask = (denom < 32u) ? ((1ULL << denom) - 1ULL) : 0xffffffffULL;

		cfg->rpu_el_bit_depth = 10u;
		for (c = 0; c < 3; c++) {
			u64 raw = (((u64)(s64)cfg->nlq_coeff_int[c][0]) << denom) |
				  ((u64)cfg->nlq_coeff[c][0] & frac_mask);
			bool neg = ((s64)raw) < 0;
			u64 shifted = (raw >> 2) | (neg ? 0xc000000000000000ULL : 0ULL);
			u64 i_part = shifted >> denom;

			if (denom > 0u && neg)
				i_part |= ~0ULL << (64u - denom);
			cfg->nlq_offset[c] <<= 2;
			cfg->nlq_coeff_int[c][0] = (s32)(s64)i_part;
			cfg->nlq_coeff[c][0] = (u32)(shifted & frac_mask);
		}
	}

	memset(reg, 0, sizeof(*reg));
	reg->composer_mode = 0;
	reg->vdr_resolution = (width & 0x1fffu) | ((height & 0x1fffu) << 13);
	reg->bit_depth = (cfg->rpu_bl_bit_depth & 0xfu) |
			 ((cfg->rpu_el_bit_depth & 0xfu) << 4) |
			 ((cfg->rpu_vdr_bit_depth & 0xfu) << 8);
	reg->coefficient_log2_denominator = denom;

	reg->bl_num_pivots_y = cfg->num_pivots[0];
	for (i = 0; i < 4; i++)
		reg->bl_pivot[i] = (cfg->pivot_value[0][2 * i] & 0x3ffu) |
				   ((cfg->pivot_value[0][2 * i + 1] & 0x3ffu) << 10);
	reg->bl_pivot[4] = cfg->pivot_value[0][8] & 0x3ffu;

	for (pi = 0; pi < 8; pi++) {
		y_order |= (cfg->poly_order[0][pi] & 0x3u) << (2 * pi);
		for (k = 0; k < 3; k++)
			reg->bl_coefficient_y[pi][k] =
				pack_fixed_30(cfg->poly_coef_int[0][pi][k],
					      cfg->poly_coef[0][pi][k], denom);
	}
	reg->bl_order = y_order;

	reg->mapping_idc_u = cfg->mapping_idc[1];
	reg->bl_num_pivots_u = cfg->num_pivots[1];
	for (i = 0; i < 2; i++)
		reg->bl_pivot_u[i] = (cfg->pivot_value[1][2 * i] & 0x3ffu) |
				     ((cfg->pivot_value[1][2 * i + 1] & 0x3ffu) << 10);
	reg->bl_pivot_u[2] = cfg->pivot_value[1][4] & 0x3ffu;
	for (pi = 0; pi < 4; pi++) {
		u_order |= (cfg->poly_order[1][pi] & 0x3u) << (2 * pi);
		for (k = 0; k < 3; k++)
			reg->bl_coefficient_u[pi][k] =
				pack_fixed_30(cfg->poly_coef_int[1][pi][k],
					      cfg->poly_coef[1][pi][k], denom);
	}
	reg->bl_order_u = u_order;
	reg->mmr_order_u = cfg->mmr_order[0];
	for (k = 0; k < 22; k++)
		pack_fixed_40(cfg->mmr_coef_int[0][k], cfg->mmr_coef[0][k],
			      denom, reg->mmr_coefficient_u[k]);

	reg->mapping_idc_v = cfg->mapping_idc[2];
	reg->bl_num_pivots_v = cfg->num_pivots[2];
	for (i = 0; i < 2; i++)
		reg->bl_pivot_v[i] = (cfg->pivot_value[2][2 * i] & 0x3ffu) |
				     ((cfg->pivot_value[2][2 * i + 1] & 0x3ffu) << 10);
	reg->bl_pivot_v[2] = cfg->pivot_value[2][4] & 0x3ffu;
	for (pi = 0; pi < 4; pi++) {
		v_order |= (cfg->poly_order[2][pi] & 0x3u) << (2 * pi);
		for (k = 0; k < 3; k++)
			reg->bl_coefficient_v[pi][k] =
				pack_fixed_30(cfg->poly_coef_int[2][pi][k],
					      cfg->poly_coef[2][pi][k], denom);
	}
	reg->bl_order_v = v_order;
	reg->mmr_order_v = cfg->mmr_order[1];
	for (k = 0; k < 22; k++)
		pack_fixed_40(cfg->mmr_coef_int[1][k], cfg->mmr_coef[1][k],
			      denom, reg->mmr_coefficient_v[k]);

	if (!cfg->disable_residual_flag) {
		reg->el_nlq_offset_y = cfg->nlq_offset[0];
		reg->el_nlq_offset_u = cfg->nlq_offset[1];
		reg->el_nlq_off_v = cfg->nlq_offset[2];
		for (k = 0; k < 3; k++) {
			reg->el_coefficient_y[k] = pack_fixed_24(cfg->nlq_coeff_int[0][k],
								 cfg->nlq_coeff[0][k], denom);
			reg->el_coefficient_u[k] = pack_fixed_24(cfg->nlq_coeff_int[1][k],
								 cfg->nlq_coeff[1][k], denom);
			reg->el_coefficient_v[k] = pack_fixed_24(cfg->nlq_coeff_int[2][k],
								 cfg->nlq_coeff[2][k], denom);
		}
	}

	return 0;
}

int meson_dovi_pack_md_core3(const u8 *dm_bytes, size_t dm_len,
			     struct meson_dovi_md_reg3 *md_reg)
{
	size_t rem, words, w;

	if (!md_reg)
		return -EINVAL;
	memset(md_reg, 0, sizeof(*md_reg));
	if (!dm_bytes || dm_len == 0)
		return 0;
	if (dm_len > 509)
		return -EOVERFLOW;

	md_reg->raw_metadata[0] = ((u32)dm_len << 8) | (u32)dm_bytes[0];
	rem = dm_len - 1;
	words = (rem + 3) / 4;
	for (w = 0; w < words; w++) {
		u32 word = 0;
		size_t b;

		for (b = 0; b < 4; b++) {
			size_t idx = 1 + w * 4 + b;

			if (idx < dm_len)
				word |= (u32)dm_bytes[idx] << (8 * b);
		}
		md_reg->raw_metadata[1 + w] = word;
	}
	md_reg->size = (u32)(words + 1);
	return 0;
}

int meson_dovi_build_output_dm_bytes(const struct meson_dovi_dm_data *in_dm,
				     u8 *out, size_t out_cap)
{
	static const u32 out_off[3] = { 0x00000000u, 0x08000000u, 0x08000000u };
	u32 nblk = 0, out_nblk, i;
	int l1_idx = -1;
	bool add_l1;
	u16 src_min_pq, src_max_pq, src_diag, avg_pq;
	size_t pos = 0;

	if (!out)
		return -EINVAL;
	if (out_cap < 71)
		return -EOVERFLOW;

	if (in_dm) {
		nblk = min_t(u32, in_dm->num_ext_blocks,
			     MESON_DOVI_MAX_EXT_BLOCKS);
		for (i = 0; i < nblk; i++) {
			if (in_dm->ext_blocks[i].level == 1u && l1_idx < 0)
				l1_idx = (int)i;
		}
	}
	add_l1 = l1_idx < 0 && nblk < MESON_DOVI_MAX_EXT_BLOCKS;
	out_nblk = nblk + (add_l1 ? 1u : 0u);

	if (in_dm) {
		out[pos++] = (u8)(((in_dm->affected_dm_metadata_id & 0x0fu) << 4) |
				  (in_dm->current_dm_metadata_id & 0x0fu));
		out[pos++] = (u8)(in_dm->scene_refresh_flag & 0xffu);
	} else {
		out[pos++] = 0;
		out[pos++] = 0;
	}

	/* Core 3 mode=5 outputs 12-bit full-range IPT with CT(0.02) */
	for (i = 0; i < 9; i++) {
		put_be16(&out[pos], (u16)k_out_dm_ipt_to_lms_q13[i]);
		pos += 2;
	}
	for (i = 0; i < 3; i++) {
		put_be32(&out[pos], out_off[i]);
		pos += 4;
	}
	for (i = 0; i < 9; i++) {
		put_be16(&out[pos], (u16)k_out_dm_ct02_q14[i]);
		pos += 2;
	}

	put_be16(&out[pos], 0xffffu);
	pos += 2;
	put_be16(&out[pos], 0);
	pos += 2;
	put_be16(&out[pos], 0);
	pos += 2;
	put_be32(&out[pos], 0);
	pos += 4;

	out[pos++] = 12u;
	out[pos++] = MESON_DOVI_CS_IPT;
	out[pos++] = 1u; /* 4:2:2 HDMI RGB tunnel (OPMODE=5) */
	out[pos++] = 1u;

	src_min_pq = in_dm ? in_dm->source_min_pq : 0u;
	src_max_pq = in_dm ? in_dm->source_max_pq : 3079u;
	src_diag = in_dm ? in_dm->source_diagonal : 42u;

	put_be16(&out[pos], src_min_pq);
	pos += 2;
	put_be16(&out[pos], src_max_pq);
	pos += 2;
	put_be16(&out[pos], src_diag);
	pos += 2;

	out[pos++] = (u8)(out_nblk & 0xffu); /* pos == 71 */

	/* Keep input L1 first, or synthesize a leading L1 block when absent */
	if (add_l1) {
		if (pos + 11 > out_cap)
			return -EOVERFLOW;
		avg_pq = (u16)(((u32)src_min_pq + (u32)src_max_pq) / 2u);
		put_be32(&out[pos], 6u);
		pos += 4;
		out[pos++] = 1u;
		put_be16(&out[pos], src_min_pq);
		pos += 2;
		put_be16(&out[pos], src_max_pq);
		pos += 2;
		put_be16(&out[pos], avg_pq);
		pos += 2;
	} else if (l1_idx >= 0) {
		const struct meson_dovi_dm_ext_block *l1 =
			&in_dm->ext_blocks[l1_idx];

		if (l1->length > MESON_DOVI_MAX_EXT_PAYLOAD)
			return -ERANGE;
		if (pos + 5 + l1->length > out_cap)
			return -EOVERFLOW;
		put_be32(&out[pos], l1->length);
		pos += 4;
		out[pos++] = l1->level;
		if (l1->length > 0) {
			memcpy(&out[pos], l1->payload, l1->length);
			pos += l1->length;
		}
	}

	for (i = 0; i < nblk; i++) {
		const struct meson_dovi_dm_ext_block *blk = &in_dm->ext_blocks[i];

		if ((int)i == l1_idx)
			continue;
		if (blk->length > MESON_DOVI_MAX_EXT_PAYLOAD)
			return -ERANGE;
		if (pos + 5 + blk->length > out_cap)
			return -EOVERFLOW;

		put_be32(&out[pos], blk->length);
		pos += 4;
		out[pos++] = blk->level;
		if (blk->length > 0) {
			memcpy(&out[pos], blk->payload, blk->length);
			pos += blk->length;
		}
	}

	return (int)pos;
}

int meson_dovi_build_hdr10_infoframe(const struct meson_dovi_vsvdb_info *vsvdb,
				     const struct meson_dovi_dm_data *dm,
				     u8 out[30])
{
	u16 rx, ry, gx, gy, bx, by, wx, wy;
	u16 max_lum = 1000u, min_lum = 50u, max_cll = 0, max_fall = 0;
	u32 sum = 0;
	unsigned int i;

	if (!out)
		return -EINVAL;

	(void)vsvdb;
	memset(out, 0, 30);
	out[0] = 0x87u; /* HDMI_INFOFRAME_TYPE_DRM */
	out[1] = 0x01u;
	out[2] = 0x1au; /* 26-byte payload */
	out[4] = 0x02u; /* SMPTE ST 2084 */
	out[5] = 0x00u; /* Static Metadata Type 1 */

	/* HDR10 output is mapped to BT.2020 + D65, never VSVDB sink primaries */
	rx = 35400u;
	ry = 14600u;
	gx = 8500u;
	gy = 39850u;
	bx = 6550u;
	by = 2300u;
	wx = 15635u;
	wy = 16450u;

	/* CTA-861.3 ordering: G, B, R, W (little-endian 16-bit) */
	out[6] = (u8)(gx & 0xffu);
	out[7] = (u8)(gx >> 8);
	out[8] = (u8)(gy & 0xffu);
	out[9] = (u8)(gy >> 8);
	out[10] = (u8)(bx & 0xffu);
	out[11] = (u8)(bx >> 8);
	out[12] = (u8)(by & 0xffu);
	out[13] = (u8)(by >> 8);
	out[14] = (u8)(rx & 0xffu);
	out[15] = (u8)(rx >> 8);
	out[16] = (u8)(ry & 0xffu);
	out[17] = (u8)(ry >> 8);
	out[18] = (u8)(wx & 0xffu);
	out[19] = (u8)(wx >> 8);
	out[20] = (u8)(wy & 0xffu);
	out[21] = (u8)(wy >> 8);

	if (dm) {
		u32 lmax = meson_dovi_pq12_to_l(dm->source_max_pq);
		u32 lmin = meson_dovi_pq12_to_l(dm->source_min_pq);

		max_lum = (u16)(lmax >> 18);
		min_lum = (u16)(((u64)lmin * 10000ULL) >> 18);
		for (i = 0; i < dm->num_ext_blocks; i++) {
			if (dm->ext_blocks[i].level == 6 &&
			    dm->ext_blocks[i].length >= 8) {
				const u8 *p = dm->ext_blocks[i].payload;
				u16 l6_max = get_be16(&p[0]);
				u16 l6_min = get_be16(&p[2]);

				if (l6_max || l6_min) {
					max_lum = l6_max;
					min_lum = l6_min;
				}
				max_cll = get_be16(&p[4]);
				max_fall = get_be16(&p[6]);
				break;
			}
		}
	}

	out[22] = (u8)(max_lum & 0xffu);
	out[23] = (u8)(max_lum >> 8);
	out[24] = (u8)(min_lum & 0xffu);
	out[25] = (u8)(min_lum >> 8);
	out[26] = (u8)(max_cll & 0xffu);
	out[27] = (u8)(max_cll >> 8);
	out[28] = (u8)(max_fall & 0xffu);
	out[29] = (u8)(max_fall >> 8);

	for (i = 0; i < 30; i++)
		sum += out[i];
	out[3] = (u8)(0u - (sum & 0xffu));

	return 30;
}

static u32 pack_lut_pair(u16 a, u16 b)
{
	return ((u32)(a & 0x7fffu)) | (((u32)(b & 0x7fffu)) << 15);
}

void meson_dovi_fill_identity_lut(struct meson_dovi_dm_lut *lut)
{
	u32 i;

	if (!lut)
		return;

	for (i = 0; i < 256u; i++) {
		u16 e0 = (u16)(16u * i);
		u16 e1 = (u16)(16u * i + 8u);

		lut->tm_lut_i[i] = pack_lut_pair(e0, e1);
		lut->tm_lut_s[i] = 0x08001000u;
		lut->sm_lut_i[i] = 0x08001000u;
		lut->sm_lut_s[i] = 0x08001000u;
		lut->g_2_l[i] = 0;
	}
}

void meson_dovi_fill_g2l_lut(enum meson_dovi_g2l_mode mode, u32 g_2_l[256])
{
	const u32 *anchors = NULL;
	u32 i;

	if (!g_2_l)
		return;

	if (mode == MESON_DOVI_G2L_SDR_BT1886)
		anchors = bt1886_q18_anchors;
	else if (mode == MESON_DOVI_G2L_HLG_1000)
		anchors = hlg_1000_q18_anchors;

	if (!anchors) {
		memset(g_2_l, 0, 256 * sizeof(u32));
		return;
	}

	for (i = 0; i < 256u; i++) {
		u32 scaled = i * 32u;
		u32 idx = scaled / 255u;
		u32 rem = scaled % 255u;

		if (idx >= 32u) {
			g_2_l[i] = anchors[32];
		} else {
			u32 a = anchors[idx];
			u32 b = anchors[idx + 1u];

			g_2_l[i] = a + (u32)div_u64((u64)(b - a) * rem + 127u, 255u);
		}
	}
}

static u16 clamp_pq12(s32 v)
{
	if (v < 0)
		return 0;
	if (v > 4095)
		return 4095u;
	return (u16)v;
}

static u16 l8_target_idx_to_pq(u8 idx)
{
	switch (idx) {
	case 1:
		return 2081u;
	case 18:
		return 2851u;
	case 27:
		return 3079u;
	case 37:
		return 3388u;
	case 48:
		return 3696u;
	default:
		return 3079u;
	}
}

void meson_dovi_extract_trim_params(const struct meson_dovi_dm_data *dm,
				    u16 target_max_pq,
				    struct meson_dovi_trim_params *out)
{
	s32 l3_min = 0, l3_max = 0, l3_avg = 0;
	u32 best_dist = U32_MAX;
	u32 i;

	if (!out)
		return;

	memset(out, 0, sizeof(*out));
	out->src_min_pq = dm ? dm->source_min_pq : 0;
	out->src_max_pq = dm ? dm->source_max_pq : 3079u;
	out->src_avg_pq = (u16)((out->src_min_pq + out->src_max_pq) / 2u);
	out->trim_slope = 2048u;
	out->trim_offset = 2048u;
	out->trim_power = 2048u;
	out->trim_chroma_wt = 2048u;
	out->trim_sat_gain = 2048u;

	if (!dm)
		return;

	for (i = 0; i < dm->num_ext_blocks; i++) {
		const struct meson_dovi_dm_ext_block *blk = &dm->ext_blocks[i];

		if (blk->level == 1 && blk->length >= 6) {
			out->src_min_pq = get_be16(&blk->payload[0]);
			out->src_max_pq = get_be16(&blk->payload[2]);
			out->src_avg_pq = get_be16(&blk->payload[4]);
		} else if (blk->level == 3 && blk->length >= 6) {
			l3_min = (s32)get_be16(&blk->payload[0]) - 2048;
			l3_max = (s32)get_be16(&blk->payload[2]) - 2048;
			l3_avg = (s32)get_be16(&blk->payload[4]) - 2048;
		}
	}
	out->src_min_pq = clamp_pq12((s32)out->src_min_pq + l3_min);
	out->src_max_pq = clamp_pq12((s32)out->src_max_pq + l3_max);
	out->src_avg_pq = clamp_pq12((s32)out->src_avg_pq + l3_avg);

	for (i = 0; i < dm->num_ext_blocks; i++) {
		const struct meson_dovi_dm_ext_block *blk = &dm->ext_blocks[i];

		if (blk->level == 2 && blk->length >= 14) {
			u16 tpq = get_be16(&blk->payload[0]);
			u32 dist = abs((int)tpq - (int)target_max_pq);

			if (dist < best_dist) {
				best_dist = dist;
				out->trim_slope = get_be16(&blk->payload[2]);
				out->trim_offset = get_be16(&blk->payload[4]);
				out->trim_power = get_be16(&blk->payload[6]);
				out->trim_chroma_wt = get_be16(&blk->payload[8]);
				out->trim_sat_gain = get_be16(&blk->payload[10]);
				out->has_trim = true;
			}
		} else if (blk->level == 8 && blk->length >= 13) {
			u16 tpq = l8_target_idx_to_pq(blk->payload[0]);
			u32 dist = abs((int)tpq - (int)target_max_pq);

			if (dist <= best_dist) {
				best_dist = dist;
				out->trim_slope = get_be16(&blk->payload[1]);
				out->trim_offset = get_be16(&blk->payload[3]);
				out->trim_power = get_be16(&blk->payload[5]);
				out->trim_chroma_wt = get_be16(&blk->payload[7]);
				out->trim_sat_gain = get_be16(&blk->payload[9]);
				out->has_trim = true;
			}
		}
	}
}

static void meson_dovi_fill_tm_lut(u16 src_min_pq, u16 src_max_pq,
				   u16 tgt_min_pq, u16 tgt_max_pq,
				   struct meson_dovi_dm_lut *lut)
{
	u32 s_min, s_max, t_min, t_max, knee, i;

	if (!lut)
		return;

	if (src_max_pq <= src_min_pq || tgt_max_pq <= tgt_min_pq ||
	    (src_max_pq <= tgt_max_pq && src_min_pq >= tgt_min_pq)) {
		meson_dovi_fill_identity_lut(lut);
		return;
	}

	s_min = src_min_pq;
	s_max = src_max_pq;
	t_min = tgt_min_pq;
	t_max = tgt_max_pq;
	knee = max(t_min + ((t_max - t_min) * 3u) / 4u, s_min);

	for (i = 0; i < 256u; i++) {
		u16 yi[2], si[2];
		int k;

		for (k = 0; k < 2; k++) {
			u32 idx = 2u * i + (u32)k;
			u32 x = (idx * 4095u + 255u) / 511u;
			u32 y;

			if (x <= t_min) {
				y = t_min;
			} else if (x <= knee || s_max <= knee) {
				y = min(x, t_max);
			} else if (x >= s_max) {
				y = t_max;
			} else {
				u64 dx = s_max - knee;
				u64 u_q12 = div64_u64((u64)(x - knee) << 12, dx);
				u64 u2 = (u_q12 * u_q12) >> 12;
				u64 u3 = (u2 * u_q12) >> 12;
				s64 h00 = (s64)(2 * u3) - (s64)(3 * u2) + 4096LL;
				s64 h10 = (s64)u3 - (s64)(2 * u2) + (s64)u_q12;
				s64 h01 = (s64)(3 * u2) - (s64)(2 * u3);
				s64 val = (h00 * (s64)knee + h10 * (s64)dx +
					   h01 * (s64)t_max + 2048LL) >> 12;

				y = (u32)clamp_t(s64, val, t_min, t_max);
			}

			yi[k] = (u16)(y & 0x0fffu);
			if (x > 0 && y < x) {
				u32 gain = (u32)div_u64((u64)y << 12, x);

				si[k] = min_t(u32, gain, 0x1000u);
			} else {
				si[k] = 0x1000u;
			}
		}
		lut->tm_lut_i[i] = pack_lut_pair(yi[0], yi[1]);
		lut->tm_lut_s[i] = pack_lut_pair(si[0], si[1]);
		lut->sm_lut_i[i] = 0x08001000u;
		lut->sm_lut_s[i] = 0x08001000u;
		lut->g_2_l[i] = 0;
	}
}

void meson_dovi_fill_tm_lut_ext(const struct meson_dovi_trim_params *trim,
				u16 tgt_min_pq, u16 tgt_max_pq,
				struct meson_dovi_dm_lut *lut)
{
	s32 slope_q12, off_pq, power_delta, sat_q12, mid, span;
	u32 i;

	if (!lut)
		return;
	if (!trim || trim->src_max_pq <= trim->src_min_pq ||
	    tgt_max_pq <= tgt_min_pq) {
		meson_dovi_fill_identity_lut(lut);
		return;
	}

	meson_dovi_fill_tm_lut(trim->src_min_pq, trim->src_max_pq,
			       tgt_min_pq, tgt_max_pq, lut);

	if (!trim->has_trim)
		return;

	slope_q12 = 4096 + (((s32)trim->trim_slope - 2048) / 2);
	off_pq = ((s32)trim->trim_offset - 2048) / 8;
	power_delta = (s32)trim->trim_power - 2048;
	sat_q12 = clamp(4096 + (((s32)trim->trim_sat_gain - 2048) / 2),
			1024, 6144);
	mid = ((s32)tgt_min_pq + (s32)tgt_max_pq) / 2;
	span = max_t(s32, (s32)tgt_max_pq - (s32)tgt_min_pq, 1);

	for (i = 0; i < 256u; i++) {
		u16 y_pair[2] = {
			(u16)(lut->tm_lut_i[i] & 0x7fffu),
			(u16)((lut->tm_lut_i[i] >> 15) & 0x7fffu),
		};
		u16 s_pair[2] = {
			(u16)(lut->tm_lut_s[i] & 0x7fffu),
			(u16)((lut->tm_lut_s[i] >> 15) & 0x7fffu),
		};
		int k;

		for (k = 0; k < 2; k++) {
			s32 y = (s32)y_pair[k];
			s32 adj = mid + (s32)(((s64)(y - mid) * slope_q12) >> 12) +
				  off_pq;
			u32 sc;

			if (power_delta != 0 && y > (s32)tgt_min_pq &&
			    y < (s32)tgt_max_pq) {
				s64 u_q10 = div_s64((s64)(y - (s32)tgt_min_pq) << 10,
						    span);
				s64 bow = (u_q10 * (1024LL - u_q10)) >> 10;

				adj += (s32)((bow * power_delta) >> 12);
			}
			y_pair[k] = (u16)clamp_t(s32, adj, tgt_min_pq, tgt_max_pq);

			sc = (u32)(((u64)s_pair[k] * (u32)sat_q12) >> 12);
			s_pair[k] = (u16)min_t(u32, sc, 0x1fffu);
		}
		lut->tm_lut_i[i] = pack_lut_pair(y_pair[0], y_pair[1]);
		lut->tm_lut_s[i] = pack_lut_pair(s_pair[0], s_pair[1]);
	}
}

int meson_dovi_control_path(const struct meson_dovi_ctrl_input *in,
			    struct meson_dovi_comp_cfg *comp_scratch,
			    struct meson_dovi_ctrl_output *out)
{
	const struct meson_dovi_dm_data *dm;
	bool is_profile5_ipt, dst_is_dv, ll_mode, tv_led;
	u32 width, height, src_bits, src_range_type;
	u32 packed[5];
	int ret;

	if (!in || !comp_scratch || !out)
		return -EINVAL;

	memset(out, 0, sizeof(*out));
	if (in->vsvdb && in->vsvdb_len > 0)
		meson_dovi_parse_vsvdb(in->vsvdb, in->vsvdb_len, &out->vsvdb);

	width = in->video_width ? in->video_width : 3840u;
	height = in->video_height ? in->video_height : 2160u;
	out->width = width;
	out->height = height;
	out->bl_width = width;
	out->bl_height = height;
	out->osd_width = in->osd_width ? in->osd_width : 1920u;
	out->osd_height = in->osd_height ? in->osd_height : 1080u;
	out->el_halfsize = in->el_halfsize;

	dm = (in->rpu && in->rpu->has_dm) ? &in->rpu->dm : NULL;
	is_profile5_ipt = dm && dm->signal_color_space == MESON_DOVI_CS_IPT;

	if (in->rpu && in->rpu->has_mapping) {
		ret = meson_dovi_rpu_to_comp_cfg(in->rpu, comp_scratch);
		if (ret)
			return ret;
		if (!in->el_enabled)
			comp_scratch->disable_residual_flag = 1u;
		ret = meson_dovi_pack_comp_regs(comp_scratch, comp_scratch,
						width, height, &out->comp_reg);
		if (ret)
			return ret;
		out->has_comp = true;
		out->el_active = in->el_enabled && !comp_scratch->disable_residual_flag;
	}

	dst_is_dv = (in->dst_format == MESON_DOVI_FMT_DOVI ||
		     in->dst_format == MESON_DOVI_FMT_DOVI_LL);
	ll_mode = (in->dst_format == MESON_DOVI_FMT_DOVI_LL) ||
		  (in->dst_format == MESON_DOVI_FMT_DOVI && in->use_ll_flag);
	tv_led = dst_is_dv && !ll_mode;
	out->dovi_ll_enable = ll_mode;

	if (tv_led) {
		ret = meson_dovi_build_output_dm_bytes(dm, out->dm_bytes, 509);
		if (ret < 0)
			return ret;
		out->dm_bytes_len = (u32)ret;
		ret = meson_dovi_pack_md_core3(out->dm_bytes, out->dm_bytes_len,
					       &out->md_reg3);
		if (ret)
			return ret;
	} else if (dm) {
		ret = meson_dovi_rpu_to_dm_bytes(dm, out->dm_bytes,
						 sizeof(out->dm_bytes));
		if (ret < 0)
			return ret;
		out->dm_bytes_len = (u32)ret;
	}

	src_bits = (dm && dm->signal_bit_depth >= 8u) ? dm->signal_bit_depth : 12u;
	if (src_bits > 16u)
		src_bits = 16u;
	if (!dm)
		src_range_type = MESON_DOVI_RANGE_FULL;
	else if (dm->signal_full_range_flag == 0)
		src_range_type = MESON_DOVI_RANGE_SMPTE;
	else if (dm->signal_full_range_flag == 1u)
		src_range_type = MESON_DOVI_RANGE_FULL;
	else
		src_range_type = MESON_DOVI_RANGE_SDI;

	{
		s16 y2rgb[9] = { 9574, 0, 13802, 9574, -1540, -5348, 9574, 17610, 0 };
		s16 raw_lms[9] = { 7222, 8771, 390, 2654, 12430, 1300, 0, 422, 15962 };
		s16 a2b_mat[9];
		u16 a2b_shift;
		u32 off_y = 16777216u, off_uv = 134217728u;
		u32 norm_off[3], rgb_off[3], norm_scale = 0;
		u16 r_min = 0, r_span = 0;

		get_signal_range(src_bits, src_range_type, &r_min, &r_span);
		out->dm_reg1.s_range = ((u32)r_min << 16) | r_span;
		out->dm_reg1.s_range_inverse =
			(u32)dovi_sdiv((s64)0xffffffffu,
				       (s32)((u32)r_span << (16u - src_bits)));

		if (dm) {
			memcpy(y2rgb, dm->ycc_to_rgb_coef, sizeof(y2rgb));
			off_y = dm->ycc_to_rgb_offset[0];
			off_uv = dm->ycc_to_rgb_offset[1];
		}

		/* Bypass normalization range follows off_y == 0 (CommitMds2KsIMap) */
		compute_cvm_bypass_norm(src_bits, off_y == 0,
					norm_off, &norm_scale);
		out->dm_reg1.frame_fmt1 = norm_scale;
		out->dm_reg1.frame_fmt2 = (norm_off[0] & 0xffffu) |
					  ((norm_off[1] & 0xffffu) << 16);
		out->dm_reg1.frame_pixel_def = norm_off[2];

		pack_m33_regs(y2rgb, 13u, packed);
		out->dm_reg1.y2rgb_coeff1 = packed[0];
		out->dm_reg1.y2rgb_coeff2 = packed[1];
		out->dm_reg1.y2rgb_coeff3 = packed[2];
		out->dm_reg1.y2rgb_coeff4 = packed[3];
		out->dm_reg1.y2rgb_coeff5 = packed[4];

		compute_yuv2rgb_offsets(y2rgb, off_y, off_uv, rgb_off);
		out->dm_reg1.y2rgb_off1 = rgb_off[0];
		out->dm_reg1.y2rgb_off2 = rgb_off[1];
		out->dm_reg1.y2rgb_off3 = rgb_off[2];
		out->dm_reg1.eotf = 1u;

		if (is_profile5_ipt) {
			memcpy(a2b_mat, k_lms_inv_ct_ratio_q14, sizeof(a2b_mat));
			a2b_shift = 14u;
		} else {
			if (dm)
				memcpy(raw_lms, dm->rgb_to_lms_coef, sizeof(raw_lms));
			a2b_shift = apply_ct04_left_m33(raw_lms, 14u, a2b_mat);
		}
		pack_m33_regs(a2b_mat, a2b_shift, packed);
		out->dm_reg1.a2b_coeff1 = packed[0];
		out->dm_reg1.a2b_coeff2 = packed[1];
		out->dm_reg1.a2b_coeff3 = packed[2];
		out->dm_reg1.a2b_coeff4 = packed[3];
		out->dm_reg1.a2b_coeff5 = packed[4];

		pack_m33_regs(k_lms_to_ictcp_dm_q12, 12u, packed);
		out->dm_reg1.c2d_coeff1 = packed[0];
		out->dm_reg1.c2d_coeff2 = packed[1];
		out->dm_reg1.c2d_coeff3 = packed[2];
		out->dm_reg1.c2d_coeff4 = packed[3];
		out->dm_reg1.c2d_coeff5 = packed[4];
	}

	if (dm) {
		u32 i;

		for (i = 0; i < dm->num_ext_blocks; i++) {
			if (dm->ext_blocks[i].level == 5 &&
			    dm->ext_blocks[i].length >= 8) {
				const u8 *p = dm->ext_blocks[i].payload;

				out->dm_reg1.active_left_top =
					((u32)get_be16(&p[4]) << 16) | get_be16(&p[0]);
				out->dm_reg1.active_bottom_right =
					((u32)get_be16(&p[6]) << 16) | get_be16(&p[2]);
				break;
			}
		}
	}

	if (tv_led || (in->dst_format == MESON_DOVI_FMT_HDR10 && in->dovi2hdr10_nomapping)) {
		meson_dovi_fill_identity_lut(&out->dm_lut1);
	} else {
		u16 t_min = out->vsvdb.valid ? out->vsvdb.t_min_pq : 0;
		u16 t_max = (in->dst_format == MESON_DOVI_FMT_SDR) ? 2081u :
			    (out->vsvdb.valid ? out->vsvdb.t_max_pq : 3079u);
		struct meson_dovi_trim_params trim;

		meson_dovi_extract_trim_params(dm, t_max, &trim);
		meson_dovi_fill_tm_lut_ext(&trim, t_min, t_max, &out->dm_lut1);
	}

	if (in->src_format == MESON_DOVI_FMT_SDR) {
		out->dm_reg1.eotf = 0;
		meson_dovi_fill_g2l_lut(MESON_DOVI_G2L_SDR_BT1886, out->dm_lut1.g_2_l);
	} else if (in->src_format == MESON_DOVI_FMT_HLG) {
		out->dm_reg1.eotf = 0;
		meson_dovi_fill_g2l_lut(MESON_DOVI_G2L_HLG_1000, out->dm_lut1.g_2_l);
	}

	/* Core 2A OSD defaults */
	{
		s16 id_q13[9] = { 8192, 0, 0, 0, 8192, 0, 0, 0, 8192 };
		u32 gw = in->osd_width ? in->osd_width : 1920u;
		u32 gh = in->osd_height ? in->osd_height : 1080u;

		out->dm_reg2.s_range = 255u;
		out->dm_reg2.s_range_inverse = (u32)dovi_sdiv((s64)0xffffffffu, 255 << 8);
		pack_m33_regs(id_q13, 13u, packed);
		out->dm_reg2.y2rgb_coeff1 = packed[0];
		out->dm_reg2.y2rgb_coeff2 = packed[1];
		out->dm_reg2.y2rgb_coeff3 = packed[2];
		out->dm_reg2.y2rgb_coeff4 = packed[3];
		out->dm_reg2.y2rgb_coeff5 = packed[4];
		out->dm_reg2.eotf = 0;
		pack_m33_regs(k_bt709_rgb_to_lms_ct_q15, 15u, packed);
		out->dm_reg2.a2b_coeff1 = packed[0];
		out->dm_reg2.a2b_coeff2 = packed[1];
		out->dm_reg2.a2b_coeff3 = packed[2];
		out->dm_reg2.a2b_coeff4 = packed[3];
		out->dm_reg2.a2b_coeff5 = packed[4];
		pack_m33_regs(k_lms_to_ictcp_dm_q12, 12u, packed);
		out->dm_reg2.c2d_coeff1 = packed[0];
		out->dm_reg2.c2d_coeff2 = packed[1];
		out->dm_reg2.c2d_coeff3 = packed[2];
		out->dm_reg2.c2d_coeff4 = packed[3];
		out->dm_reg2.c2d_coeff5 = packed[4];
		out->dm_reg2.vdr_res = (gw & 0x1fffu) | ((gh & 0x1fffu) << 13);
		meson_dovi_fill_identity_lut(&out->dm_lut2);
		meson_dovi_fill_g2l_lut(MESON_DOVI_G2L_SDR_BT1886, out->dm_lut2.g_2_l);
	}

	/* Core 3 output DM: ICtCp_DM -> LMS_ct(0.04) (Q14) */
	pack_m33_regs(k_ictcp_dm_to_lms_q14, 14u, packed);
	out->dm_reg3.d2c_coeff1 = packed[0];
	out->dm_reg3.d2c_coeff2 = packed[1];
	out->dm_reg3.d2c_coeff3 = packed[2];
	out->dm_reg3.d2c_coeff4 = packed[3];
	out->dm_reg3.d2c_coeff5 = packed[4];

	out->dm_reg3.eotf_param1 = 0;
	out->dm_reg3.eotf_param2 = 0x9c400000u;
	out->dm_reg3.output_range2 = 0;

	if (tv_led) {
		out->core3_bypass_omap = false;
		out->core3_op_mode = MESON_DOVI_CORE3_YCC_TUNNEL_RGB8;
		out->core3_diag_ctrl = 0;

		pack_m33_regs(k_lms_ct_ratio_q14, 14u, packed);
		out->dm_reg3.b2a_coeff1 = packed[0];
		out->dm_reg3.b2a_coeff2 = packed[1];
		out->dm_reg3.b2a_coeff3 = packed[2];
		out->dm_reg3.b2a_coeff4 = packed[3];
		out->dm_reg3.b2a_coeff5 = packed[4];

		out->dm_reg3.ipt_scale = 0x00000fffu;
		out->dm_reg3.ipt_off1 = 0;
		out->dm_reg3.ipt_off2 = 0x00000800u;
		out->dm_reg3.ipt_off3 = 0x00000800u;
		out->dm_reg3.output_range1 = 0x0000fff0u;

		pack_m33_regs(k_lms_to_ipt_q12, 12u, packed);
		out->dm_reg3.rgb2yuv_coeff_reg1 = packed[0];
		out->dm_reg3.rgb2yuv_coeff_reg2 = packed[1];
		out->dm_reg3.rgb2yuv_coeff_reg3 = packed[2];
		out->dm_reg3.rgb2yuv_coeff_reg4 = packed[3];
		out->dm_reg3.rgb2yuv_coeff_reg5 = packed[4];
		out->dm_reg3.rgb2yuv_off0 = 0;
		out->dm_reg3.rgb2yuv_off1 = 0x00000800u;
		out->dm_reg3.rgb2yuv_off2 = 0x00000800u;
	} else if (ll_mode) {
		s16 b2a_mat[9];
		u16 b2a_shift = 12u;

		out->core3_op_mode = MESON_DOVI_CORE3_HDR10_RGB10;
		out->dm_reg3.output_range1 = 0x00010000u;

		if (out->vsvdb.valid) {
			out->dm_reg3.eotf_param1 =
				meson_dovi_pq12_to_l(out->vsvdb.t_min_pq);
			out->dm_reg3.eotf_param2 =
				meson_dovi_pq12_to_l(out->vsvdb.t_max_pq);
		} else {
			out->dm_reg3.eotf_param1 = 0;
			out->dm_reg3.eotf_param2 = 0x0fa00000u;
		}

		if (out->vsvdb.valid &&
		    build_vsvdb_lms_ct_to_rgb(&out->vsvdb, b2a_mat, &b2a_shift))
			pack_m33_regs(b2a_mat, b2a_shift, packed);
		else
			pack_m33_regs(k_lms_ct_to_bt2020_rgb_q12, 12u, packed);
		out->dm_reg3.b2a_coeff1 = packed[0];
		out->dm_reg3.b2a_coeff2 = packed[1];
		out->dm_reg3.b2a_coeff3 = packed[2];
		out->dm_reg3.b2a_coeff4 = packed[3];
		out->dm_reg3.b2a_coeff5 = packed[4];

		if (!in->ll_rgb_desired) {
			out->core3_diag_ctrl = 0x20u;
			out->dm_reg3.ipt_scale = 0x00000db0u;
			out->dm_reg3.ipt_off1 = 0x00000100u;
			out->dm_reg3.ipt_off2 = 0x00000800u;
			out->dm_reg3.ipt_off3 = 0x00000800u;
			pack_m33_regs(k_bt2020_rgb_to_ycc_q15, 15u, packed);
			out->dm_reg3.rgb2yuv_coeff_reg1 = packed[0];
			out->dm_reg3.rgb2yuv_coeff_reg2 = packed[1];
			out->dm_reg3.rgb2yuv_coeff_reg3 = packed[2];
			out->dm_reg3.rgb2yuv_coeff_reg4 = packed[3];
			out->dm_reg3.rgb2yuv_coeff_reg5 = packed[4];
			out->dm_reg3.rgb2yuv_off0 = 0x00000100u;
			out->dm_reg3.rgb2yuv_off1 = 0x00000800u;
			out->dm_reg3.rgb2yuv_off2 = 0x00000800u;
		} else {
			out->core3_diag_ctrl = 0x03u;
			out->dm_reg3.ipt_scale = 0x00000fffu;
			out->dm_reg3.ipt_off1 = 0;
			out->dm_reg3.ipt_off2 = 0x00000800u;
			out->dm_reg3.ipt_off3 = 0x00000800u;
			pack_m33_regs(k_identity_q0, 0u, packed);
			out->dm_reg3.rgb2yuv_coeff_reg1 = packed[0];
			out->dm_reg3.rgb2yuv_coeff_reg2 = packed[1];
			out->dm_reg3.rgb2yuv_coeff_reg3 = packed[2];
			out->dm_reg3.rgb2yuv_coeff_reg4 = packed[3];
			out->dm_reg3.rgb2yuv_coeff_reg5 = packed[4];
			out->dm_reg3.rgb2yuv_off0 = 0;
			out->dm_reg3.rgb2yuv_off1 = 0;
			out->dm_reg3.rgb2yuv_off2 = 0;
		}
	} else if (in->dst_format == MESON_DOVI_FMT_HDR10) {
		out->core3_op_mode = MESON_DOVI_CORE3_HDR10_RGB10;
		out->core3_diag_ctrl = 0;
		out->dm_reg3.eotf_param1 = 0;
		out->dm_reg3.eotf_param2 = 0x0fa00000u;

		pack_m33_regs(k_lms_ct_to_bt2020_rgb_q12, 12u, packed);
		out->dm_reg3.b2a_coeff1 = packed[0];
		out->dm_reg3.b2a_coeff2 = packed[1];
		out->dm_reg3.b2a_coeff3 = packed[2];
		out->dm_reg3.b2a_coeff4 = packed[3];
		out->dm_reg3.b2a_coeff5 = packed[4];

		out->dm_reg3.ipt_scale = 0x00000db0u;
		out->dm_reg3.ipt_off1 = 0x00000100u;
		out->dm_reg3.ipt_off2 = 0x00000800u;
		out->dm_reg3.ipt_off3 = 0x00000800u;
		out->dm_reg3.output_range1 = 0x00010000u;

		pack_m33_regs(k_bt2020_rgb_to_ycc_q15, 15u, packed);
		out->dm_reg3.rgb2yuv_coeff_reg1 = packed[0];
		out->dm_reg3.rgb2yuv_coeff_reg2 = packed[1];
		out->dm_reg3.rgb2yuv_coeff_reg3 = packed[2];
		out->dm_reg3.rgb2yuv_coeff_reg4 = packed[3];
		out->dm_reg3.rgb2yuv_coeff_reg5 = packed[4];
		out->dm_reg3.rgb2yuv_off0 = 0x00000100u;
		out->dm_reg3.rgb2yuv_off1 = 0x00000800u;
		out->dm_reg3.rgb2yuv_off2 = 0x00000800u;
	} else {
		out->core3_op_mode = MESON_DOVI_CORE3_SDR_RGB8;
		out->core3_diag_ctrl = 0;
		out->dm_reg3.eotf_param1 = 0x0000999au;
		out->dm_reg3.eotf_param2 = 0x01900000u;

		pack_m33_regs(k_lms_ct_to_bt709_rgb_q12, 12u, packed);
		out->dm_reg3.b2a_coeff1 = packed[0];
		out->dm_reg3.b2a_coeff2 = packed[1];
		out->dm_reg3.b2a_coeff3 = packed[2];
		out->dm_reg3.b2a_coeff4 = packed[3];
		out->dm_reg3.b2a_coeff5 = packed[4];

		out->dm_reg3.ipt_scale = 0x00000db0u;
		out->dm_reg3.ipt_off1 = 0x00000100u;
		out->dm_reg3.ipt_off2 = 0x00000800u;
		out->dm_reg3.ipt_off3 = 0x00000800u;
		out->dm_reg3.output_range1 = 0x00010000u;

		pack_m33_regs(k_bt709_rgb_to_ycc_q15, 15u, packed);
		out->dm_reg3.rgb2yuv_coeff_reg1 = packed[0];
		out->dm_reg3.rgb2yuv_coeff_reg2 = packed[1];
		out->dm_reg3.rgb2yuv_coeff_reg3 = packed[2];
		out->dm_reg3.rgb2yuv_coeff_reg4 = packed[3];
		out->dm_reg3.rgb2yuv_coeff_reg5 = packed[4];
		out->dm_reg3.rgb2yuv_off0 = 0x00000100u;
		out->dm_reg3.rgb2yuv_off1 = 0x00000800u;
		out->dm_reg3.rgb2yuv_off2 = 0x00000800u;
	}

	if (dst_is_dv) {
		out->vsif_param.dolby_vision_signal = 1;
		out->vsif_param.lowlatency = ll_mode ? 1 : 0;
		out->vsif_param.src_dm_version = 0;
		out->vsif_param.eff_tmax_pq = 0;
		out->vsif_param.bt2020_container = 1;

		if (dm) {
			u32 i;

			for (i = 0; i < dm->num_ext_blocks; i++) {
				const struct meson_dovi_dm_ext_block *blk = &dm->ext_blocks[i];

				if (blk->level == 11 && blk->length >= 4) {
					out->vsif_param.l11_md_present = 1;
					out->vsif_param.content_type = blk->payload[0];
					out->vsif_param.intended_white_point = blk->payload[1];
					out->vsif_param.l11_byte2 = blk->payload[2];
					out->vsif_param.l11_byte3 = blk->payload[3];
				} else if (blk->level == 255 && blk->length >= 3) {
					out->vsif_param.auxi_md_present = 1;
					out->vsif_param.auxi_runmode = blk->payload[0];
					out->vsif_param.auxi_runversion = blk->payload[1];
					out->vsif_param.auxi_debug0 = blk->payload[2];
				}
			}
		}

		ret = meson_dovi_build_vsif(&out->vsvdb, &out->vsif_param,
					    out->vsif_buf, sizeof(out->vsif_buf));
		if (ret < 0)
			return ret;
		out->vsif_len = (u32)ret;
	} else if (in->dst_format == MESON_DOVI_FMT_HDR10) {
		ret = meson_dovi_build_hdr10_infoframe(&out->vsvdb, dm,
						       out->hdr10_if_buf);
		if (ret < 0)
			return ret;
		out->hdr10_if_len = (u32)ret;
	}

	return 0;
}
