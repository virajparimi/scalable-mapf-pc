window.HELP_IMPROVE_VIDEOJS = false;


$(document).ready(function() {
    // Check for click events on the navbar burger icon
    $(".navbar-burger").click(function() {
        $(".navbar-burger").toggleClass("is-active");
        $(".navbar-menu").toggleClass("is-active");
    });

    var options = {
			slidesToScroll: 1,
			slidesToShow: 1,
			loop: true,
			infinite: true,
			autoplay: true,
			autoplaySpeed: 5000,
			// The library's defaults show 2-3 slides between 481 and 768 px; keep one slide at every width
			breakpoints: [
				{ changePoint: 480, slidesToShow: 1, slidesToScroll: 1 },
				{ changePoint: 640, slidesToShow: 1, slidesToScroll: 1 },
				{ changePoint: 768, slidesToShow: 1, slidesToScroll: 1 },
			],
    }

    // The clips run longer than one slide, so only the figures advance on their own
    bulmaCarousel.attach('#results-carousel', options);
    bulmaCarousel.attach('#runs-carousel', $.extend({}, options, { autoplay: false }));

    var copy = document.querySelector('.bibtex-copy');
    if (navigator.clipboard) {
        copy.addEventListener('click', function() {
            navigator.clipboard.writeText(copy.parentNode.querySelector('code').innerText).then(function() {
                copy.textContent = 'Copied';
                setTimeout(function() { copy.textContent = 'Copy'; }, 1500);
            });
        });
    } else {
        copy.hidden = true;
    }
})
