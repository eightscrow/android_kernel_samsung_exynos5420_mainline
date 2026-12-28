// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sound card of the Samsung Galaxy Tab S 10.5 with the WM5102 codec
 *
 * Copyright (C) 2012 Wolfson Microelectronics
 * Copyright (C) 2012 Samsung Electronics Co., Ltd.
 * Copyright (C) 2026 eightscrow
 *
 * The clocks follow mainline Linux bells.c and Samsung 3.4
 * adonisuniv_wm5102.c: FLL1 makes the system clock from the crystal while
 * the codec has work, and FLL2 follows the bit clock of the modem in a call.
 */

#include <linux/input-event-codes.h>
#include <linux/mfd/arizona/core.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/jack.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "../codecs/wm5102.h"
#include "i2s.h"

#define CRYSTAL_RATE		24000000
#define ASYNCCLK_RATE		(48000 * 512)

enum { LINK_MEDIA, LINK_MODEM };

struct chagall_card {
	struct snd_soc_card card;
	struct snd_soc_jack jack;
	unsigned int sysclk_rate;
};

static struct snd_soc_dai *chagall_codec_dai(struct snd_soc_card *card,
					     int link)
{
	return snd_soc_rtd_to_codec(snd_soc_get_pcm_runtime(card,
							    &card->dai_link[link]),
				    0);
}

static int chagall_run_fll1(struct snd_soc_component *codec, unsigned int rate)
{
	return snd_soc_component_set_pll(codec, WM5102_FLL1,
					 ARIZONA_FLL_SRC_MCLK1, CRYSTAL_RATE,
					 rate);
}

static int chagall_set_sysclk_rate(struct snd_soc_card *card, unsigned int rate)
{
	struct chagall_card *chagall = snd_soc_card_get_drvdata(card);
	struct snd_soc_component *codec =
		chagall_codec_dai(card, LINK_MEDIA)->component;
	int ret;

	ret = snd_soc_component_set_sysclk(codec, ARIZONA_CLK_SYSCLK,
					   ARIZONA_CLK_SRC_FLL1, rate,
					   SND_SOC_CLOCK_IN);
	if (ret)
		return ret;

	/* A call or another stream can keep FLL1 running. */
	if (snd_soc_component_get_bias_level(codec) > SND_SOC_BIAS_STANDBY) {
		ret = chagall_run_fll1(codec, rate);
		if (ret) {
			snd_soc_component_set_sysclk(codec, ARIZONA_CLK_SYSCLK,
						     ARIZONA_CLK_SRC_FLL1,
						     chagall->sysclk_rate,
						     SND_SOC_CLOCK_IN);
			return ret;
		}
	}

	chagall->sysclk_rate = rate;

	return 0;
}

static int chagall_set_bias_level(struct snd_soc_card *card,
				  struct snd_soc_dapm_context *dapm,
				  enum snd_soc_bias_level level)
{
	struct chagall_card *chagall = snd_soc_card_get_drvdata(card);
	struct snd_soc_component *codec =
		chagall_codec_dai(card, LINK_MEDIA)->component;

	if (dapm->dev != codec->dev || level != SND_SOC_BIAS_PREPARE ||
	    dapm->bias_level != SND_SOC_BIAS_STANDBY)
		return 0;

	return chagall_run_fll1(codec, chagall->sysclk_rate);
}

static int chagall_set_bias_level_post(struct snd_soc_card *card,
				       struct snd_soc_dapm_context *dapm,
				       enum snd_soc_bias_level level)
{
	struct snd_soc_component *codec =
		chagall_codec_dai(card, LINK_MEDIA)->component;

	if (dapm->dev != codec->dev || level != SND_SOC_BIAS_STANDBY)
		return 0;

	return chagall_run_fll1(codec, 0);
}

static int chagall_media_hw_params(struct snd_pcm_substream *substream,
				   struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	int ret;

	snd_soc_dapm_mutex_lock(rtd->card);
	ret = chagall_set_sysclk_rate(rtd->card, params_rate(params) % 8000 ?
				     45158400 : 49152000);
	snd_soc_dapm_mutex_unlock(rtd->card);

	return ret;
}

static const struct snd_soc_ops chagall_media_ops = {
	.hw_params = chagall_media_hw_params,
};

/* The modem sends two slots of 16 bits */
static int chagall_modem_hw_params(struct snd_pcm_substream *substream,
				   struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);

	return snd_soc_dai_set_pll(snd_soc_rtd_to_codec(rtd, 0), WM5102_FLL2,
				   ARIZONA_FLL_SRC_AIF2BCLK,
				   2 * 16 * params_rate(params), ASYNCCLK_RATE);
}

static void chagall_modem_shutdown(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *dai = snd_soc_rtd_to_codec(rtd, 0);

	/* playback and capture close one after the other */
	if (!snd_soc_dai_active(dai))
		snd_soc_dai_set_pll(dai, WM5102_FLL2, 0, 0, 0);
}

static const struct snd_soc_ops chagall_modem_ops = {
	.hw_params = chagall_modem_hw_params,
	.shutdown = chagall_modem_shutdown,
};

/* The buttons of a headset, by the resistance in ohms */
static const struct arizona_micd_range chagall_buttons[] = {
	{ .max = 139, .key = KEY_MEDIA },
	{ .max = 295, .key = KEY_VOLUMEUP },
	{ .max = 752, .key = KEY_VOLUMEDOWN },
};

static struct snd_soc_jack_pin chagall_jack_pins[] = {
	{ .pin = "Headphone", .mask = SND_JACK_HEADPHONE | SND_JACK_LINEOUT },
	{ .pin = "Headset Mic", .mask = SND_JACK_MICROPHONE },
};

static int chagall_add_jack(struct snd_soc_card *card,
			    struct snd_soc_component *codec)
{
	struct chagall_card *chagall = snd_soc_card_get_drvdata(card);
	struct arizona *arizona = dev_get_drvdata(codec->dev->parent);
	int ret;

	arizona->pdata.micd_ranges = chagall_buttons;
	arizona->pdata.num_micd_ranges = ARRAY_SIZE(chagall_buttons);

	ret = snd_soc_card_jack_new_pins(card, "Headset Jack",
					 SND_JACK_HEADSET | SND_JACK_LINEOUT |
					 SND_JACK_BTN_0 | SND_JACK_BTN_1 |
					 SND_JACK_BTN_2, &chagall->jack,
					 chagall_jack_pins,
					 ARRAY_SIZE(chagall_jack_pins));
	if (ret)
		return ret;

	return snd_soc_component_set_jack(codec, &chagall->jack, NULL);
}

static int chagall_late_probe(struct snd_soc_card *card)
{
	struct snd_soc_dai *media = chagall_codec_dai(card, LINK_MEDIA);
	struct snd_soc_dai *modem = chagall_codec_dai(card, LINK_MODEM);
	struct snd_soc_component *codec = media->component;
	int ret;

	/* the crystal is the only reference of FLL1 */
	ret = snd_soc_component_set_pll(codec, WM5102_FLL1_REFCLK,
					ARIZONA_FLL_SRC_NONE, 0, 0);
	if (ret)
		return ret;

	ret = chagall_set_sysclk_rate(card, 49152000);
	if (ret)
		return ret;

	ret = snd_soc_dai_set_sysclk(media, ARIZONA_CLK_SYSCLK, 0, 0);
	if (ret)
		return ret;

	/* the crystal keeps FLL2 alive while the modem sends no clock */
	ret = snd_soc_component_set_pll(codec, WM5102_FLL2_REFCLK,
					ARIZONA_FLL_SRC_MCLK1, CRYSTAL_RATE,
					ASYNCCLK_RATE);
	if (ret)
		return ret;

	ret = snd_soc_component_set_sysclk(codec, ARIZONA_CLK_ASYNCCLK,
					   ARIZONA_CLK_SRC_FLL2, ASYNCCLK_RATE,
					   SND_SOC_CLOCK_IN);
	if (ret)
		return ret;

	ret = snd_soc_dai_set_sysclk(modem, ARIZONA_CLK_ASYNCCLK, 0, 0);
	if (ret)
		return ret;

	return chagall_add_jack(card, codec);
}

/* User space selects the paths by these names, as on bytcr_wm5102 */
static const struct snd_soc_dapm_widget chagall_widgets[] = {
	SND_SOC_DAPM_HP("Headphone", NULL),
	SND_SOC_DAPM_SPK("Speaker", NULL),
	SND_SOC_DAPM_MIC("Headset Mic", NULL),
	SND_SOC_DAPM_MIC("Internal Mic", NULL),
};

static const struct snd_kcontrol_new chagall_switches[] = {
	SOC_DAPM_PIN_SWITCH("Headphone"),
	SOC_DAPM_PIN_SWITCH("Speaker"),
	SOC_DAPM_PIN_SWITCH("Headset Mic"),
	SOC_DAPM_PIN_SWITCH("Internal Mic"),
};

SND_SOC_DAILINK_DEFS(media,
	DAILINK_COMP_ARRAY(COMP_CPU(SAMSUNG_I2S_DAI)),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "wm5102-aif1")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(modem,
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "wm5102-aif2")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()));

static struct snd_soc_dai_link chagall_links[] = {
	[LINK_MEDIA] = {
		.name = "Media",
		.stream_name = "Media",
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBP_CFP,
		.ops = &chagall_media_ops,
		SND_SOC_DAILINK_REG(media),
	},
	[LINK_MODEM] = {
		.name = "Modem",
		.stream_name = "Modem",
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBC_CFC,
		.ops = &chagall_modem_ops,
		SND_SOC_DAILINK_REG(modem),
	},
};

static void chagall_put_node(void *np)
{
	of_node_put(np);
}

static struct device_node *chagall_get_node(struct device *dev,
					    const char *property)
{
	struct device_node *np = of_parse_phandle(dev->of_node, property, 0);
	int ret;

	if (!np)
		return ERR_PTR(-EINVAL);

	ret = devm_add_action_or_reset(dev, chagall_put_node, np);

	return ret ? ERR_PTR(ret) : np;
}

static int chagall_audio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *i2s, *codec;
	struct chagall_card *chagall;
	struct snd_soc_card *card;
	int ret;

	chagall = devm_kzalloc(dev, sizeof(*chagall), GFP_KERNEL);
	if (!chagall)
		return -ENOMEM;

	i2s = chagall_get_node(dev, "samsung,i2s-controller");
	if (IS_ERR(i2s))
		return dev_err_probe(dev, PTR_ERR(i2s), "no I2S controller\n");

	codec = chagall_get_node(dev, "samsung,audio-codec");
	if (IS_ERR(codec))
		return dev_err_probe(dev, PTR_ERR(codec), "no codec\n");

	chagall_links[LINK_MEDIA].cpus->of_node = i2s;
	chagall_links[LINK_MEDIA].platforms->of_node = i2s;
	chagall_links[LINK_MEDIA].codecs->of_node = codec;
	chagall_links[LINK_MODEM].codecs->of_node = codec;

	card = &chagall->card;
	card->dev = dev;
	card->owner = THIS_MODULE;
	card->dai_link = chagall_links;
	card->num_links = ARRAY_SIZE(chagall_links);
	card->dapm_widgets = chagall_widgets;
	card->num_dapm_widgets = ARRAY_SIZE(chagall_widgets);
	card->controls = chagall_switches;
	card->num_controls = ARRAY_SIZE(chagall_switches);
	card->late_probe = chagall_late_probe;
	card->set_bias_level = chagall_set_bias_level;
	card->set_bias_level_post = chagall_set_bias_level_post;
	snd_soc_card_set_drvdata(card, chagall);

	ret = snd_soc_of_parse_card_name(card, "model");
	if (ret)
		return ret;

	ret = snd_soc_of_parse_audio_routing(card, "audio-routing");
	if (ret)
		return ret;

	return devm_snd_soc_register_card(dev, card);
}

static const struct of_device_id chagall_audio_of_match[] = {
	{ .compatible = "samsung,chagall-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, chagall_audio_of_match);

static struct platform_driver chagall_audio_driver = {
	.probe = chagall_audio_probe,
	.driver = {
		.name = "chagall-audio",
		.of_match_table = chagall_audio_of_match,
		.pm = &snd_soc_pm_ops,
	},
};
module_platform_driver(chagall_audio_driver);

MODULE_DESCRIPTION("Sound card of the Samsung Galaxy Tab S 10.5");
MODULE_LICENSE("GPL");
